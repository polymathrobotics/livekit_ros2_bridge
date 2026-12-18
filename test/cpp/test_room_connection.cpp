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
#include <future>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "core/room_connection.hpp"
#include "gtest/gtest.h"
#include "livekit/room_delegate.h"
#include "protocol/constants.hpp"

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

// The detached-thread body of sendByteStream (construct/write/close against the LiveKit SDK) needs a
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
