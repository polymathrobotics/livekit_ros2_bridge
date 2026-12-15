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
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "core/room_connection.hpp"
#include "gtest/gtest.h"
#include "protocol/constants.hpp"
#include "support/detached_task.hpp"
#include "support/fake_room_connection.hpp"
#include "support/scoped_log_capture.hpp"
#include "support/zombie_test_support.hpp"

namespace livekit_ros2_bridge
{
namespace
{

// The runner-job body of sendByteStream (construct/write/close against the LiveKit SDK) needs a
// live room and is exercised by integration, like the rest of SdkRoomConnection. These tests cover
// the synchronous guards that run before any job is queued, on a connection that was never
// started: payload validation and the local-participant precondition. The latter is the exact
// synchronous throw SubscriptionLeaseManager::dispatchEchoOnce catches to report "none".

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

// Runs the helpers the SDK connection queues its blocking calls through (and the fake sends through)
// on real threads. The glue around them, such as finding the publication, needs a live room and is
// not covered here.
class QueuedBlockingCallTest : public test_support::ZombieSafeFixture
{
protected:
  static constexpr std::chrono::milliseconds kReturnsWithin{2000};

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
};

TEST_F(QueuedBlockingCallTest, SubscribeReturnsQueuedAndRunsOffTheCallingThread)
{
  const auto connection = makeConnection();
  const auto gate = makeGate();
  const auto job_thread = std::make_shared<std::thread::id>();

  const auto runner = connection->blockingCalls();
  auto queued = std::make_shared<std::atomic<bool>>(false);
  ASSERT_TRUE(test_support::finishesWithin(kReturnsWithin, [runner, gate, job_thread, queued]() {
    queued->store(queueRemoteTrackSubscribe(*runner, "participant-1", "TR_a", [gate, job_thread]() {
      *job_thread = std::this_thread::get_id();
      gate.pass();
    }));
  }));

  EXPECT_TRUE(queued->load());
  ASSERT_TRUE(gate.waitEntered());
  EXPECT_NE(*job_thread, std::this_thread::get_id());
}

TEST_F(QueuedBlockingCallTest, SubscribeFailureIsLoggedAsRemoteTrackSubscribeFailed)
{
  // Inline spawn: the job has finished by the time the call returns.
  const auto connection = makeConnection(FakeSpawnMode::Inline);
  test_support::ScopedLogCapture log_capture;

  const bool queued = queueRemoteTrackSubscribe(
    *connection->blockingCalls(), "participant-1", "TR_a", []() { throw std::runtime_error("subscribe exploded"); });

  EXPECT_TRUE(queued);
  EXPECT_EQ(
    log_capture.countLines(
      {"event=remote_track_subscribe_failed",
       "participant_identity=participant-1",
       "track_sid=TR_a",
       "subscribe exploded"}),
    1U);
  EXPECT_EQ(log_capture.countLines({"event=blocking_call_failed"}), 0U);
}

TEST_F(QueuedBlockingCallTest, SubscribeReturnsFalseWhenTheRunnerRefusesTheJob)
{
  const auto connection = makeConnection(FakeSpawnMode::Thread, singleSlotOptions());
  occupyRunner(connection);
  auto ran = std::make_shared<std::atomic<bool>>(false);

  const bool queued =
    queueRemoteTrackSubscribe(*connection->blockingCalls(), "participant-1", "TR_a", [ran]() { ran->store(true); });

  EXPECT_FALSE(queued);
  EXPECT_FALSE(ran->load());
}

TEST_F(QueuedBlockingCallTest, SendByteStreamReturnsPromptlyWhileTheWriteIsHeld)
{
  const auto connection = makeConnection();
  const auto gate = makeGate();
  connection->state->send_byte_stream_hook = [gate](const std::string &) { gate.pass(); };

  ASSERT_TRUE(test_support::finishesWithin(kReturnsWithin, [connection]() {
    connection->sendByteStream(protocol::kEchoOnceTopic, "/map", protocol::kCdrContentType, makeCdr(), "participant-1");
  }));

  ASSERT_TRUE(gate.waitEntered());
  gate.open();
  ASSERT_TRUE(connection->blockingCalls()->waitIdle(kReturnsWithin));
  ASSERT_EQ(connection->state->sent_byte_streams.size(), 1U);
  EXPECT_EQ(connection->state->sent_byte_streams.front().name, "/map");
}

TEST_F(QueuedBlockingCallTest, SendByteStreamThrowsAtTheRunnerCap)
{
  const auto connection = makeConnection(FakeSpawnMode::Thread, singleSlotOptions());
  occupyRunner(connection);

  try {
    connection->sendByteStream(protocol::kEchoOnceTopic, "/map", protocol::kCdrContentType, makeCdr(), "participant-1");
    FAIL() << "Expected std::runtime_error";
  } catch (const std::runtime_error & error) {
    EXPECT_STREQ(error.what(), "Too many blocking SDK calls outstanding.");
  }
  EXPECT_TRUE(connection->state->sent_byte_streams.empty());
}

TEST_F(QueuedBlockingCallTest, SendByteStreamThrowsOnceTheRunnerIsClosed)
{
  const auto connection = makeConnection();
  connection->blockingCalls()->close();

  EXPECT_THROW(
    connection->sendByteStream(protocol::kEchoOnceTopic, "/map", protocol::kCdrContentType, makeCdr(), "participant-1"),
    std::runtime_error);
}

}  // namespace
}  // namespace livekit_ros2_bridge
