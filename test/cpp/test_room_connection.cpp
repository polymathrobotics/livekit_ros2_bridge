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

#include <array>
#include <chrono>
#include <cstdint>
#include <future>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "core/room_connection.hpp"
#include "gtest/gtest.h"
#include "livekit/room.h"
#include "livekit/room_delegate.h"
#include "protocol/constants.hpp"
#include "support/detached_task.hpp"
#include "utils/try_start_task.hpp"

namespace livekit_ros2_bridge
{
namespace
{

TEST(RoomConnectionRpcTest, ReportsConnectedOnlyAfterAllStartupMethodsAreRegistered)
{
  std::set<std::string> registered;
  std::promise<std::set<std::string>> connected;
  const auto connection =
    createRoomConnection([&](livekit::Room & room, livekit::RoomDelegate & delegate, const LiveKitConfig &) {
      delegate.onConnectionStateChanged(room, {livekit::ConnectionState::Connected});
      return [&](const std::string & method, livekit::LocalParticipant::RpcHandler handler) {
        EXPECT_TRUE(registered.insert(method).second);
        EXPECT_EQ(handler({}), method);
      };
    });
  ASSERT_TRUE(connection->registerRpc("first", [](const auto &) { return "first"; }));
  ASSERT_TRUE(connection->registerRpc("second", [](const auto &) { return "second"; }));
  RoomEventCallbacks callbacks;
  callbacks.on_state_changed = [&](livekit::ConnectionState state) {
    EXPECT_EQ(state, livekit::ConnectionState::Connected);
    connected.set_value(registered);
  };
  connection->start({}, std::move(callbacks));
  auto methods = connected.get_future();
  ASSERT_EQ(methods.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_EQ(methods.get(), (std::set<std::string>{"first", "second"}));
  EXPECT_FALSE(connection->registerRpc("late", [](const auto &) { return "late"; }));
  connection->stop();
  EXPECT_TRUE(connection->registerRpc("next", [](const auto &) { return "next"; }));
}

TEST(RoomConnectionRpcTest, RoomEosDuringFirstRegistrationCancelsActivationBeforeAnyStateChange)
{
  // Reentering the room delegate under the registration lock could deadlock even stop().
  const auto end_during_registration = []() {
    std::promise<void> finished;
    int registrations = 0;
    const auto connection =
      createRoomConnection([&](livekit::Room & room, livekit::RoomDelegate & delegate, const LiveKitConfig &) {
        return [&](const std::string &, livekit::LocalParticipant::RpcHandler) {
          if (++registrations != 1) {
            return;
          }
          finished.set_value_at_thread_exit();
          delegate.onRoomEos(room, {});
          // A late Connected event must not revive this room.
          delegate.onConnectionStateChanged(room, {livekit::ConnectionState::Connected});
        };
      });
    ASSERT_TRUE(connection->registerRpc("first", [](const auto &) { return "first"; }));
    ASSERT_TRUE(connection->registerRpc("second", [](const auto &) { return "second"; }));
    RoomEventCallbacks callbacks;
    callbacks.on_state_changed = [](livekit::ConnectionState) { ADD_FAILURE() << "Ended room was activated"; };
    callbacks.on_remote_tracks_ready = []() { ADD_FAILURE() << "Late Connected event reached the ended room"; };
    connection->start({}, std::move(callbacks));
    EXPECT_EQ(finished.get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);
    connection->stop();
    EXPECT_EQ(registrations, 1);
  };
  ASSERT_TRUE(test_support::finishesWithin(std::chrono::seconds(3), end_during_registration));
}

void disconnectDuringRegistration()
{
  std::promise<void> registering;
  std::promise<void> resume;
  std::promise<void> finished;
  std::weak_ptr<void> room_lifetime;
  livekit::Room * room = nullptr;
  livekit::RoomDelegate * delegate = nullptr;
  const auto connection =
    createRoomConnection([&](livekit::Room & sdk_room, livekit::RoomDelegate & listener, const LiveKitConfig &) {
      room = &sdk_room;
      delegate = &listener;
      // Only the room owns this handler. Observe its destruction without keeping the room alive.
      auto marker = std::make_shared<int>();
      room_lifetime = marker;
      room->registerByteStreamHandler("lifetime", [marker](auto, const auto &) {});
      return [&](const std::string &, livekit::LocalParticipant::RpcHandler) {
        finished.set_value_at_thread_exit();
        registering.set_value();
        EXPECT_EQ(resume.get_future().wait_for(std::chrono::seconds(5)), std::future_status::ready);
      };
    });
  ASSERT_TRUE(connection->registerRpc("method", [](const auto &) { return "response"; }));
  RoomEventCallbacks callbacks;
  callbacks.on_state_changed = [](livekit::ConnectionState) { ADD_FAILURE() << "Disconnected room was activated"; };
  callbacks.on_remote_tracks_ready = []() { ADD_FAILURE() << "Late Connected event reached the ended room"; };
  connection->start({}, std::move(callbacks));
  ASSERT_EQ(registering.get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);

  // LiveKit forwards these events in order, then clears the participant's method table at EOS.
  delegate->onConnectionStateChanged(*room, {livekit::ConnectionState::Disconnected});
  std::promise<void> disconnecting;
  auto disconnected = std::async(std::launch::async, [&]() {
    disconnecting.set_value();
    delegate->onDisconnected(*room, {});
  });
  ASSERT_EQ(disconnecting.get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_EQ(disconnected.wait_for(std::chrono::milliseconds(50)), std::future_status::timeout);
  resume.set_value();
  ASSERT_EQ(disconnected.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  disconnected.get();
  ASSERT_EQ(finished.get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  ASSERT_FALSE(room_lifetime.expired());
  delegate->onConnectionStateChanged(*room, {livekit::ConnectionState::Connected});
  delegate->onRoomEos(*room, {});
  connection->stop();
  EXPECT_TRUE(room_lifetime.expired());
}

TEST(RoomConnectionRpcTest, DisconnectCancelsActivationButDelaysSdkCleanupUntilRegistrationReturns)
{
  // A lost wakeup would also block the async future's destructor.
  ASSERT_TRUE(test_support::finishesWithin(std::chrono::seconds(6), disconnectDuringRegistration));
}

TEST(RoomConnectionTest, ConcurrentStopsWaitForTheConnectionTaskAndAllowRestart)
{
  const auto connecting = std::make_shared<std::promise<void>>();
  const auto restarted = std::make_shared<std::promise<void>>();
  std::promise<void> release;
  const auto resume = release.get_future().share();
  const std::shared_ptr<RoomConnection> connection = createRoomConnection(
    [connecting, restarted, resume](
      livekit::Room &, livekit::RoomDelegate &, const LiveKitConfig & config) -> RegisterRpcMethod {
      if (config.url == "initial") {
        connecting->set_value();
        EXPECT_EQ(resume.wait_for(std::chrono::seconds(5)), std::future_status::ready);
      } else {
        restarted->set_value();
      }
      return {};
    });
  connection->start({"initial", ""}, {});
  ASSERT_EQ(connecting->get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);

  const auto stop = [connection]() { connection->stop(); };
  test_support::DetachedTask first(stop);
  test_support::DetachedTask second(stop);
  ASSERT_TRUE(first.waitForStart(std::chrono::seconds(2)));
  ASSERT_TRUE(second.waitForStart(std::chrono::seconds(2)));
  EXPECT_FALSE(first.waitFor(std::chrono::milliseconds(50)));
  EXPECT_FALSE(second.waitFor(std::chrono::milliseconds(50)));
  release.set_value();
  ASSERT_TRUE(first.waitFor(std::chrono::seconds(2)));
  ASSERT_TRUE(second.waitFor(std::chrono::seconds(2)));
  first.get();
  second.get();

  connection->start({"restart", ""}, {});
  EXPECT_EQ(restarted->get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_TRUE(test_support::finishesWithin(std::chrono::seconds(2), stop));
}

TEST(RoomConnectionRpcTest, FailedHandlerCopyLeavesTheBridgeDisconnected)
{
  struct Handler
  {
    Handler() = default;
    Handler(Handler &&) = default;

    Handler(const Handler &)
    {
      throw std::runtime_error("handler copy failed");
    }

    std::string operator()(const livekit::RpcInvocationData &) const
    {
      return "response";
    }
  };

  std::promise<void> finished;
  const auto connection =
    createRoomConnection([&](livekit::Room & room, livekit::RoomDelegate & delegate, const LiveKitConfig &) {
      finished.set_value_at_thread_exit();
      delegate.onConnectionStateChanged(room, {livekit::ConnectionState::Connected});
      return [](const std::string &, livekit::LocalParticipant::RpcHandler) {
        ADD_FAILURE() << "Failed handler reached the SDK";
      };
    });
  ASSERT_TRUE(connection->registerRpc("method", Handler{}));
  RoomEventCallbacks callbacks;
  callbacks.on_state_changed = [](livekit::ConnectionState) { ADD_FAILURE() << "Failed room was activated"; };
  connection->start({}, std::move(callbacks));
  EXPECT_EQ(finished.get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  connection->stop();
}

TEST(RoomConnectionRpcTest, FailedRegistrationLeavesTheBridgeDisconnected)
{
  std::promise<void> finished;
  const auto connection =
    createRoomConnection([&](livekit::Room & room, livekit::RoomDelegate & delegate, const LiveKitConfig &) {
      delegate.onConnectionStateChanged(room, {livekit::ConnectionState::Connected});
      return [&](const std::string &, livekit::LocalParticipant::RpcHandler) {
        finished.set_value_at_thread_exit();
        throw std::runtime_error("registration failed");
      };
    });
  ASSERT_TRUE(connection->registerRpc("method", [](const auto &) { return "response"; }));
  RoomEventCallbacks callbacks;
  callbacks.on_state_changed = [](livekit::ConnectionState) { ADD_FAILURE() << "Failed room was activated"; };
  connection->start({}, std::move(callbacks));
  EXPECT_EQ(finished.get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  connection->stop();
}

TEST(InFlightTaskTest, ReleasesCapturedPayloadBeforeSlotReuse)
{
  std::array<std::future<void>, 1> tasks;
  auto payload = std::make_shared<int>(42);
  const std::weak_ptr<int> retained = payload;
  ASSERT_TRUE(tryStartTask(tasks, [payload = std::move(payload)]() { EXPECT_EQ(*payload, 42); }));
  ASSERT_EQ(tasks.front().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_TRUE(retained.expired());
}

TEST(InFlightTaskTest, RejectsExcessWorkAndReusesACompletedSlot)
{
  std::array<std::future<void>, 1> tasks;
  std::promise<void> release;
  ASSERT_TRUE(tryStartTask(tasks, [resume = release.get_future()]() {
    EXPECT_EQ(resume.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  }));
  EXPECT_FALSE(tryStartTask(tasks, []() { ADD_FAILURE() << "Excess work was queued"; }));

  release.set_value();
  ASSERT_EQ(tasks.front().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  std::promise<void> sent;
  ASSERT_TRUE(tryStartTask(tasks, [&]() { sent.set_value(); }));
  tasks = {};
  EXPECT_EQ(sent.get_future().wait_for(std::chrono::seconds::zero()), std::future_status::ready);
}

TEST(RoomConnectionSendByteStreamTest, DisconnectUnblocksTheWriterBeforeJoiningIt)
{
  std::promise<void> writing;
  std::promise<void> disconnect;
  std::promise<void> finished;
  std::array<std::future<void>, 1> tasks;
  ASSERT_TRUE(tryStartTask(tasks, [&, interrupted = disconnect.get_future()]() {
    writing.set_value();
    // Bound the failure if shutdown tries to join the writer before disconnecting.
    EXPECT_EQ(interrupted.wait_for(std::chrono::seconds(2)), std::future_status::ready);
    finished.set_value_at_thread_exit();
  }));
  ASSERT_EQ(writing.get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);

  disconnectAndJoinByteStreams(tasks, [&]() { disconnect.set_value(); });

  EXPECT_FALSE(tasks.front().valid());
  EXPECT_EQ(finished.get_future().wait_for(std::chrono::seconds::zero()), std::future_status::ready);
}

// The asynchronous body of sendByteStream (construct/write/close against the LiveKit SDK) needs a
// live room and is exercised by integration, like the rest of SdkRoomConnection. These tests cover
// the synchronous guards that run before any thread is spawned, on a connection that was never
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

}  // namespace
}  // namespace livekit_ros2_bridge
