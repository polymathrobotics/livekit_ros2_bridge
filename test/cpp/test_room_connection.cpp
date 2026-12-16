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
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "core/room_connection.hpp"
#include "gtest/gtest.h"
#include "protocol/constants.hpp"
#include "support/detached_task.hpp"
#include "support/fake_room_connection.hpp"
#include "support/ros_test_support.hpp"
#include "support/scoped_log_capture.hpp"
#include "support/zombie_test_support.hpp"

namespace livekit_ros2_bridge
{
namespace
{

// The sendByteStream job body needs a live room and is exercised by integration. These tests cover
// the synchronous guards before any job is queued, on a connection that was never started: payload
// validation and the local-participant throw that SubscriptionLeaseManager::dispatchEchoOnce catches.

std::shared_ptr<const std::vector<std::uint8_t>> makeCdr()
{
  return std::make_shared<const std::vector<std::uint8_t>>(std::vector<std::uint8_t>{0x01, 0x02, 0x03});
}

TEST(RoomConnectionSendByteStreamTest, NullPayloadThrowsInvalidArgument)
{
  const auto connection = createRoomConnection();
  EXPECT_THROW(
    connection->sendByteStream(protocol::kEchoOnceTopic, "/map", protocol::kCdrContentType, nullptr, "participant-1"),
    std::invalid_argument);
}

TEST(RoomConnectionSendByteStreamTest, UnavailableLocalParticipantThrowsRuntimeError)
{
  // Never started, so there is no local participant; the send must throw synchronously rather than
  // spawn a sender thread.
  const auto connection = createRoomConnection();
  EXPECT_THROW(
    connection->sendByteStream(protocol::kEchoOnceTopic, "/map", protocol::kCdrContentType, makeCdr(), "participant-1"),
    std::runtime_error);
}

TEST(RoomConnectionRemoteTrackTest, SubscribeAndSnapshotRefuseOutsideARoomEvent)
{
  // The SDK's publication maps are only safe to read inside its room-event callbacks.
  const auto connection = createRoomConnection();
  EXPECT_FALSE(connection->subscribeRemoteTrack("participant-1", "TR_a"));
  EXPECT_TRUE(connection->remoteTrackSnapshot().empty());
}

TEST(RoomConnectionRemoteTrackTest, ATrackWithAPendingSubscribeIsNotSubscribedAndItsFlagIsNotRead)
{
  PendingRemoteSubscribes pending;
  ASSERT_TRUE(pending.tryAdd("TR_a"));
  int reads = 0;

  const bool subscribed = remoteTrackSubscribed(pending, "TR_a", [&reads]() {
    ++reads;
    return true;
  });

  EXPECT_FALSE(subscribed);
  EXPECT_EQ(reads, 0);
}

TEST(RoomConnectionRemoteTrackTest, ATrackWithoutAPendingSubscribeReportsItsOwnFlag)
{
  PendingRemoteSubscribes pending;
  ASSERT_TRUE(pending.tryAdd("TR_other"));

  EXPECT_TRUE(remoteTrackSubscribed(pending, "TR_a", []() { return true; }));
  EXPECT_FALSE(remoteTrackSubscribed(pending, "TR_a", []() { return false; }));
}

TEST(RoomConnectionDataTrackTest, DirectSdkPublishThrowIsLoggedOnceAndRethrown)
{
  test_support::ScopedRclcppInit rclcpp_init;
  test_support::ScopedLogCapture logs;

  bool threw = false;
  try {
    (void)callDataTrackPublish(
      "lkros.data.test", []() -> DataTrackPublishResult { throw std::runtime_error("sdk publish failed"); });
  } catch (const std::runtime_error & error) {
    threw = true;
    EXPECT_STREQ(error.what(), "sdk publish failed");
  }

  EXPECT_TRUE(threw);
  EXPECT_EQ(
    logs.countLines({"event=data_track_publish_failed", "track_name=lkros.data.test", "error=\"sdk publish failed\""}),
    1U);
}

TEST(RoomConnectionDataTrackTest, ReturnedSdkPublishErrorIsLeftForTheCallerToLog)
{
  test_support::ScopedRclcppInit rclcpp_init;
  test_support::ScopedLogCapture logs;

  const auto result = callDataTrackPublish("lkros.data.test", []() {
    livekit::PublishDataTrackError error;
    error.code = livekit::PublishDataTrackErrorCode::DISCONNECTED;
    error.message = "not connected";
    return DataTrackPublishResult::failure(std::move(error));
  });

  ASSERT_FALSE(result);
  EXPECT_EQ(result.error().code, livekit::PublishDataTrackErrorCode::DISCONNECTED);
  EXPECT_EQ(result.error().message, "not connected");
  EXPECT_EQ(logs.countLines({"event=data_track_publish_failed", "track_name=lkros.data.test"}), 0U);
}

// Runs the helpers the SDK connection queues its blocking calls through (and the fake sends through)
// on real threads. The glue around them, such as finding the publication, needs a live room and is
// not covered here.
class QueuedBlockingCallTest : public test_support::ZombieSafeFixture
{
protected:
  static constexpr std::chrono::milliseconds kReturnsWithin = test_support::Gate::kDefaultWait;
  static constexpr const char * kRunnerRefusedMessage =
    "Blocking SDK call was refused: the runner is closed, too many are outstanding, or the thread could not start.";

  static utils::BlockingCallRunner::Options singleSlotOptions()
  {
    utils::BlockingCallRunner::Options options;
    options.max_alive = 1U;
    options.required_headroom = 0U;
    return options;
  }

  // Occupies the runner's only slot until the returned gate opens.
  test_support::Gate occupyRunner(const std::shared_ptr<FakeRoomConnection> & connection)
  {
    const auto gate = makeGate();
    EXPECT_TRUE(
      connection->blockingCalls()->run("occupier", [gate](utils::BlockingCallRunner::Lease &) { gate.pass(); }));
    EXPECT_TRUE(gate.waitEntered());
    return gate;
  }

  static std::string refusalMessage(
    const std::shared_ptr<FakeRoomConnection> & connection, const std::shared_ptr<ByteStreamSendCounter> & counter)
  {
    try {
      queueByteStreamSend(*connection->blockingCalls(), counter, []() {});
    } catch (const std::runtime_error & error) {
      return error.what();
    }
    return "";
  }

  // Fills the byte-stream sub-limit with sends held on `gate`.
  void fillByteStreamSubLimit(
    const std::shared_ptr<FakeRoomConnection> & connection,
    const std::shared_ptr<ByteStreamSendCounter> & counter,
    const test_support::Gate & gate)
  {
    for (std::size_t sent = 0; sent < kMaxOutstandingByteStreamSends; ++sent) {
      queueByteStreamSend(*connection->blockingCalls(), counter, [gate]() { gate.pass(); });
    }
    ASSERT_TRUE(gate.waitEntered(kMaxOutstandingByteStreamSends));
  }
};

TEST_F(QueuedBlockingCallTest, SubscribeReturnsQueuedAndRunsOffTheCallingThread)
{
  const auto connection = makeConnection();
  const auto gate = makeGate();
  const auto pending = std::make_shared<PendingRemoteSubscribes>();
  const auto runner = connection->blockingCalls();
  auto queued = std::make_shared<std::atomic<bool>>(false);

  // The held job cannot finish, so returning at all means it did not run on the calling thread.
  ASSERT_TRUE(test_support::finishesWithin(kReturnsWithin, [runner, pending, gate, queued]() {
    queued->store(queueRemoteTrackSubscribe(*runner, pending, "participant-1", "TR_a", [gate]() { gate.pass(); }));
  }));

  EXPECT_TRUE(queued->load());
  ASSERT_TRUE(gate.waitEntered());
}

TEST_F(QueuedBlockingCallTest, SubscribeFailureIsLoggedAsRemoteTrackSubscribeFailed)
{
  // Inline spawn: the job has finished by the time the call returns.
  const auto connection = makeConnection(FakeSpawnMode::Inline);
  test_support::ScopedLogCapture log_capture;

  const bool queued = queueRemoteTrackSubscribe(
    *connection->blockingCalls(), std::make_shared<PendingRemoteSubscribes>(), "participant-1", "TR_a", []() {
      throw std::runtime_error("subscribe exploded");
    });

  EXPECT_TRUE(queued);
  EXPECT_EQ(
    log_capture.countLines(
      {"event=remote_track_subscribe_failed",
       "participant_identity=participant-1",
       "track_sid=TR_a",
       "reason=subscribe_call_failed",
       "subscribe exploded"}),
    1U);
  EXPECT_EQ(log_capture.countLines({"event=blocking_call_failed", "label=remote_track_subscribe"}), 0U);
}

TEST_F(QueuedBlockingCallTest, SubscribeReturnsFalseWhenTheRunnerRefusesTheJob)
{
  const auto connection = makeConnection(FakeSpawnMode::Thread, singleSlotOptions());
  occupyRunner(connection);
  auto ran = std::make_shared<std::atomic<bool>>(false);
  const auto pending = std::make_shared<PendingRemoteSubscribes>();

  const bool queued = queueRemoteTrackSubscribe(
    *connection->blockingCalls(), pending, "participant-1", "TR_a", [ran]() { ran->store(true); });

  EXPECT_FALSE(queued);
  EXPECT_FALSE(ran->load());
  EXPECT_FALSE(pending->contains("TR_a"));
}

TEST_F(QueuedBlockingCallTest, SubscribeOnAClosedRunnerReturnsFalseAndReleasesItsSid)
{
  const auto connection = makeConnection();
  connection->blockingCalls()->close();
  const auto pending = std::make_shared<PendingRemoteSubscribes>();
  auto ran = std::make_shared<std::atomic<bool>>(false);

  const bool queued = queueRemoteTrackSubscribe(
    *connection->blockingCalls(), pending, "participant-1", "TR_a", [ran]() { ran->store(true); });

  EXPECT_FALSE(queued);
  EXPECT_FALSE(ran->load());
  EXPECT_FALSE(pending->contains("TR_a"));
}

TEST_F(QueuedBlockingCallTest, DuplicateSubscribeForAPendingSidQueuesNothingUntilItFinishes)
{
  const auto connection = makeConnection();
  const auto runner = connection->blockingCalls();
  const auto pending = std::make_shared<PendingRemoteSubscribes>();
  const auto gate = makeGate();
  const auto later_runs = std::make_shared<std::atomic<int>>(0);
  ASSERT_TRUE(queueRemoteTrackSubscribe(*runner, pending, "participant-1", "TR_a", [gate]() { gate.pass(); }));
  ASSERT_TRUE(gate.waitEntered());

  const bool duplicate_accepted =
    queueRemoteTrackSubscribe(*runner, pending, "participant-1", "TR_a", [later_runs]() { later_runs->fetch_add(1); });

  EXPECT_TRUE(duplicate_accepted);
  EXPECT_TRUE(pending->contains("TR_a"));
  EXPECT_EQ(runner->aliveCount(), 1U);

  const bool other_sid_accepted =
    queueRemoteTrackSubscribe(*runner, pending, "participant-1", "TR_b", [later_runs]() { later_runs->fetch_add(10); });
  EXPECT_TRUE(other_sid_accepted);

  gate.open();
  ASSERT_TRUE(runner->waitIdle(kReturnsWithin));
  EXPECT_EQ(later_runs->load(), 10);
  EXPECT_FALSE(pending->contains("TR_a"));

  const bool after_release = queueRemoteTrackSubscribe(
    *runner, pending, "participant-1", "TR_a", [later_runs]() { later_runs->fetch_add(100); });
  EXPECT_TRUE(after_release);
  ASSERT_TRUE(runner->waitIdle(kReturnsWithin));
  EXPECT_EQ(later_runs->load(), 110);
}

TEST_F(QueuedBlockingCallTest, SubscribeThatThrowsReleasesItsSid)
{
  const auto connection = makeConnection(FakeSpawnMode::Inline);
  const auto pending = std::make_shared<PendingRemoteSubscribes>();
  const auto runner = connection->blockingCalls();
  ASSERT_TRUE(
    queueRemoteTrackSubscribe(*runner, pending, "participant-1", "TR_a", []() { throw std::runtime_error("boom"); }));
  EXPECT_FALSE(pending->contains("TR_a"));

  auto ran = std::make_shared<std::atomic<bool>>(false);
  EXPECT_TRUE(queueRemoteTrackSubscribe(*runner, pending, "participant-1", "TR_a", [ran]() { ran->store(true); }));
  EXPECT_TRUE(ran->load());
}

TEST_F(QueuedBlockingCallTest, SubscribeDiscardedUnrunReleasesItsSid)
{
  const auto connection = makeConnection(FakeSpawnMode::Manual);
  const auto pending = std::make_shared<PendingRemoteSubscribes>();
  ASSERT_TRUE(queueRemoteTrackSubscribe(*connection->blockingCalls(), pending, "participant-1", "TR_a", []() {}));
  ASSERT_TRUE(pending->contains("TR_a"));

  connection->discardPendingJobs();

  EXPECT_FALSE(pending->contains("TR_a"));
}

TEST_F(QueuedBlockingCallTest, FakeSubscribeReturnsQueuedAndMarksTheTrackSubscribedOnlyWhenTheJobRuns)
{
  const auto connection = makeConnection(FakeSpawnMode::Manual);
  connection->setRemoteTrackSnapshot({RoomConnection::RemoteTrackSnapshotEntry{
    "participant-1", "TR_a", "track", livekit::TrackKind::KIND_AUDIO, false}});

  EXPECT_TRUE(connection->subscribeRemoteTrack("participant-1", "TR_a"));

  EXPECT_EQ(connection->pendingJobCount(), 1U);
  ASSERT_EQ(connection->remoteTrackSnapshot().size(), 1U);
  EXPECT_FALSE(connection->remoteTrackSnapshot().front().subscribed);

  // The SDK flag can flip before the job returns; the snapshot still reports the pending track unsubscribed.
  connection->emitRemoteTrackSubscribed(
    "participant-1", connection->makeSyntheticRemoteTrack(livekit::TrackKind::KIND_AUDIO, "TR_a"), "track");
  EXPECT_FALSE(connection->remoteTrackSnapshot().front().subscribed);

  EXPECT_EQ(connection->runAll(), 1U);

  EXPECT_TRUE(connection->remoteTrackSnapshot().front().subscribed);
  EXPECT_TRUE(connection->subscribeRemoteTrack("participant-1", "TR_a"));
  EXPECT_EQ(connection->pendingJobCount(), 0U);
}

TEST_F(QueuedBlockingCallTest, FakeSubscribeForAPendingTrackQueuesNoSecondJob)
{
  const auto connection = makeConnection(FakeSpawnMode::Manual);
  connection->setRemoteTrackSnapshot({RoomConnection::RemoteTrackSnapshotEntry{
    "participant-1", "TR_a", "track", livekit::TrackKind::KIND_AUDIO, false}});

  EXPECT_TRUE(connection->subscribeRemoteTrack("participant-1", "TR_a"));
  EXPECT_TRUE(connection->subscribeRemoteTrack("participant-1", "TR_a"));

  EXPECT_EQ(connection->state->subscribe_remote_track_calls.size(), 2U);
  EXPECT_EQ(connection->pendingJobCount(), 1U);
}

TEST_F(QueuedBlockingCallTest, ByteStreamSendRunsOffTheCallingThread)
{
  const auto connection = makeConnection();
  const auto gate = makeGate();
  const auto counter = std::make_shared<ByteStreamSendCounter>(0U);
  const auto runner = connection->blockingCalls();

  // The held job cannot finish, so returning at all means it did not run on the calling thread.
  ASSERT_TRUE(test_support::finishesWithin(
    kReturnsWithin, [runner, counter, gate]() { queueByteStreamSend(*runner, counter, [gate]() { gate.pass(); }); }));

  ASSERT_TRUE(gate.waitEntered());
}

TEST_F(QueuedBlockingCallTest, ByteStreamSendsAreLimitedWithoutFillingTheRunner)
{
  const auto connection = makeConnection();
  const auto runner = connection->blockingCalls();
  const auto counter = std::make_shared<ByteStreamSendCounter>(0U);
  const auto gate = makeGate();
  fillByteStreamSubLimit(connection, counter, gate);

  EXPECT_EQ(refusalMessage(connection, counter), "Too many byte-stream sends outstanding.");

  // The shared runner still has room for other work, such as media jobs.
  EXPECT_EQ(runner->aliveCount(), kMaxOutstandingByteStreamSends);
  EXPECT_TRUE(runner->run("media", [](utils::BlockingCallRunner::Lease &) {}));

  gate.open();
  ASSERT_TRUE(runner->waitIdle(kReturnsWithin));
  EXPECT_EQ(counter->load(), 0U);
  EXPECT_EQ(refusalMessage(connection, counter), "");
}

TEST_F(QueuedBlockingCallTest, ByteStreamSendThatThrowsReleasesItsSlot)
{
  const auto connection = makeConnection(FakeSpawnMode::Inline);
  const auto counter = std::make_shared<ByteStreamSendCounter>(0U);

  for (std::size_t attempt = 0; attempt <= kMaxOutstandingByteStreamSends; ++attempt) {
    ASSERT_NO_THROW(
      queueByteStreamSend(*connection->blockingCalls(), counter, []() { throw std::runtime_error("write exploded"); }));
  }

  EXPECT_EQ(counter->load(), 0U);
}

TEST_F(QueuedBlockingCallTest, ByteStreamSendRefusedByTheRunnerReleasesItsSlot)
{
  const auto connection = makeConnection(FakeSpawnMode::Thread, singleSlotOptions());
  occupyRunner(connection);
  const auto counter = std::make_shared<ByteStreamSendCounter>(0U);

  EXPECT_EQ(refusalMessage(connection, counter), kRunnerRefusedMessage);
  EXPECT_EQ(counter->load(), 0U);
}

TEST_F(QueuedBlockingCallTest, ByteStreamSendDiscardedUnrunReleasesItsSlot)
{
  const auto connection = makeConnection(FakeSpawnMode::Manual);
  const auto counter = std::make_shared<ByteStreamSendCounter>(0U);
  queueByteStreamSend(*connection->blockingCalls(), counter, []() {});
  ASSERT_EQ(counter->load(), 1U);

  connection->discardPendingJobs();

  EXPECT_EQ(counter->load(), 0U);
}

TEST_F(QueuedBlockingCallTest, ByteStreamSendOnAClosedRunnerThrowsAndReleasesItsSlot)
{
  const auto connection = makeConnection();
  connection->blockingCalls()->close();
  const auto counter = std::make_shared<ByteStreamSendCounter>(0U);

  EXPECT_EQ(refusalMessage(connection, counter), kRunnerRefusedMessage);
  EXPECT_EQ(counter->load(), 0U);
}

TEST_F(QueuedBlockingCallTest, FakeSendByteStreamReturnsWhileWritesAreHeldAndAppliesTheSubLimit)
{
  const auto connection = makeConnection();
  const auto gate = makeGate();
  connection->state->send_byte_stream_hook = [gate](const std::string &) { gate.pass(); };

  ASSERT_TRUE(test_support::finishesWithin(kReturnsWithin, [connection]() {
    for (std::size_t sent = 0; sent < kMaxOutstandingByteStreamSends; ++sent) {
      connection->sendByteStream(
        protocol::kEchoOnceTopic, "/map", protocol::kCdrContentType, makeCdr(), "participant-1");
    }
  }));
  ASSERT_TRUE(gate.waitEntered(kMaxOutstandingByteStreamSends));

  try {
    connection->sendByteStream(protocol::kEchoOnceTopic, "/map", protocol::kCdrContentType, makeCdr(), "participant-1");
    FAIL() << "Expected std::runtime_error";
  } catch (const std::runtime_error & error) {
    EXPECT_STREQ(error.what(), "Too many byte-stream sends outstanding.");
  }

  gate.open();
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kReturnsWithin));
  ASSERT_EQ(connection->state->sent_byte_streams.size(), kMaxOutstandingByteStreamSends);
  EXPECT_EQ(connection->state->sent_byte_streams.front().name, "/map");
}

}  // namespace
}  // namespace livekit_ros2_bridge
