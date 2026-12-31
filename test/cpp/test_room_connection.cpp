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
#include "support/fake_room_connection.hpp"
#include "support/ros_test_support.hpp"
#include "support/scoped_log_capture.hpp"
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

TEST(RoomConnectionTest, FailedStateNotificationDoesNotReportAConnectionFailure)
{
  test_support::ScopedLogCapture logs;
  std::promise<void> finished;
  const auto connection =
    createRoomConnection([](livekit::Room & room, livekit::RoomDelegate & delegate, const LiveKitConfig &) {
      delegate.onConnectionStateChanged(room, {livekit::ConnectionState::Connected});
      return [](const std::string &, livekit::LocalParticipant::RpcHandler) {};
    });
  RoomEventCallbacks callbacks;
  callbacks.on_state_changed = [&](livekit::ConnectionState state) {
    EXPECT_EQ(state, livekit::ConnectionState::Connected);
    finished.set_value_at_thread_exit();
    throw std::runtime_error("diagnostics failed");
  };
  connection->start({}, std::move(callbacks));
  ASSERT_EQ(finished.get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  connection->stop();
  EXPECT_EQ(logs.countLines({"event=room_connected"}), 1U);
  EXPECT_EQ(logs.countLines({"event=connection_state_notification_failed", "diagnostics failed"}), 1U);
  EXPECT_EQ(logs.countLines({"event=room_connect_failed"}), 0U);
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

void expectDisconnectToWaitForRegistration(
  livekit::Room & room, livekit::RoomDelegate & delegate, std::promise<void> & resume)
{
  std::future<void> disconnected;
  {
    // Restore the global log handler before a stuck async future can block in its destructor.
    test_support::ScopedLogCapture logs;
    disconnected = std::async(std::launch::async, [&]() { delegate.onDisconnected(room, {}); });
    EXPECT_TRUE(test_support::waitUntil([&]() { return logs.countLines({"event=room_disconnected"}) == 1U; }));
    EXPECT_EQ(disconnected.wait_for(std::chrono::milliseconds(50)), std::future_status::timeout);
  }
  resume.set_value();
  ASSERT_EQ(disconnected.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  disconnected.get();
}

void disconnectDuringRegistration()
{
  std::promise<void> registering;
  std::promise<void> resume;
  std::promise<void> finished;
  std::weak_ptr<void> room_lifetime;
  livekit::Room * room = nullptr;
  livekit::RoomDelegate * delegate = nullptr;
  int registrations = 0;
  const auto connection =
    createRoomConnection([&](livekit::Room & sdk_room, livekit::RoomDelegate & listener, const LiveKitConfig &) {
      room = &sdk_room;
      delegate = &listener;
      // Only the room owns this handler. Observe its destruction without keeping the room alive.
      auto marker = std::make_shared<int>();
      room_lifetime = marker;
      sdk_room.registerByteStreamHandler("lifetime", [marker](auto, const auto &) {});
      return [&](const std::string &, livekit::LocalParticipant::RpcHandler) {
        if (++registrations != 1) {
          return;
        }
        finished.set_value_at_thread_exit();
        registering.set_value();
        EXPECT_EQ(resume.get_future().wait_for(std::chrono::seconds(5)), std::future_status::ready);
      };
    });
  ASSERT_TRUE(connection->registerRpc("first", [](const auto &) { return "first"; }));
  ASSERT_TRUE(connection->registerRpc("second", [](const auto &) { return "second"; }));
  RoomEventCallbacks callbacks;
  callbacks.on_state_changed = [](livekit::ConnectionState) { ADD_FAILURE() << "Disconnected room was activated"; };
  callbacks.on_remote_tracks_ready = []() { ADD_FAILURE() << "Late Connected event reached the ended room"; };
  connection->start({}, std::move(callbacks));
  ASSERT_EQ(registering.get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);

  // LiveKit forwards these events in order, then clears the participant's method table at EOS.
  delegate->onConnectionStateChanged(*room, {livekit::ConnectionState::Disconnected});
  ASSERT_NO_FATAL_FAILURE(expectDisconnectToWaitForRegistration(*room, *delegate, resume));
  ASSERT_EQ(finished.get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  ASSERT_FALSE(room_lifetime.expired());
  delegate->onConnectionStateChanged(*room, {livekit::ConnectionState::Connected});
  delegate->onRoomEos(*room, {});
  connection->stop();
  EXPECT_TRUE(room_lifetime.expired());
  EXPECT_EQ(registrations, 1);
}

TEST(RoomConnectionRpcTest, DisconnectCancelsActivationButDelaysSdkCleanupUntilRegistrationReturns)
{
  // A lost wakeup would also block the async future's destructor.
  ASSERT_TRUE(test_support::finishesWithin(std::chrono::seconds(6), disconnectDuringRegistration));
}

TEST(RoomConnectionRpcTest, SynchronousDisconnectOnRegisteringThreadCancelsWithoutDeadlock)
{
  const auto run_sync_disconnect = []() {
    std::promise<void> finished;
    int registrations = 0;
    const auto connection =
      createRoomConnection([&](livekit::Room & room, livekit::RoomDelegate & delegate, const LiveKitConfig &) {
        delegate.onConnectionStateChanged(room, {livekit::ConnectionState::Connected});
        return [&](const std::string &, livekit::LocalParticipant::RpcHandler) {
          if (++registrations != 1) {
            return;
          }
          finished.set_value_at_thread_exit();
          delegate.onDisconnected(room, {});
        };
      });
    ASSERT_TRUE(connection->registerRpc("first", [](const auto &) { return "first"; }));
    ASSERT_TRUE(connection->registerRpc("second", [](const auto &) { return "second"; }));
    RoomEventCallbacks callbacks;
    callbacks.on_state_changed = [](livekit::ConnectionState) { ADD_FAILURE() << "Disconnected room was activated"; };
    connection->start({}, std::move(callbacks));
    EXPECT_EQ(finished.get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);
    connection->stop();
    EXPECT_EQ(registrations, 1);
  };
  ASSERT_TRUE(test_support::finishesWithin(std::chrono::seconds(3), run_sync_disconnect));
}

TEST(RoomConnectionTest, EmptyConnectCallbackThrowsInvalidArgument)
{
  EXPECT_THROW(createRoomConnection(ConnectRoom{}), std::invalid_argument);
}

TEST(FakeRoomConnectionTest, RegistrationReopensOnlyBetweenStopAndRestart)
{
  const auto stop_and_restart = []() {
    int stop_calls = 0;
    FakeRoomConnection connection;
    connection.state->stop_hook = [&stop_calls](FakeRoomConnection & room) {
      ++stop_calls;
      EXPECT_FALSE(room.registerRpc("during-stop", [](const auto &) { return "late"; }));
    };
    connection.start({}, {});
    connection.stop();
    EXPECT_EQ(stop_calls, 1);
    EXPECT_TRUE(connection.registerRpc("before-restart", [](const auto &) { return "ok"; }));
    connection.start({}, {});
    EXPECT_FALSE(connection.registerRpc("after-restart", [](const auto &) { return "late"; }));
    connection.stop();
    EXPECT_EQ(stop_calls, 2);
    EXPECT_TRUE(connection.registerRpc("after-stop", [](const auto &) { return "ok"; }));
  };
  ASSERT_TRUE(test_support::finishesWithin(std::chrono::seconds(3), stop_and_restart));
}

TEST(RoomConnectionTest, ConcurrentStopsWaitForTheConnectionTaskAndAllowRestart)
{
  test_support::ScopedLogCapture logs;
  const auto entered = std::make_shared<std::promise<void>>();
  const auto registrations = std::make_shared<int>(0);
  std::promise<void> release;
  const auto resume = release.get_future().share();
  const auto install = [entered, registrations, resume](const std::string &, livekit::LocalParticipant::RpcHandler) {
    if (++*registrations == 1) {
      entered->set_value();
      EXPECT_EQ(resume.wait_for(std::chrono::seconds(5)), std::future_status::ready);
    }
  };
  const std::shared_ptr<RoomConnection> connection =
    createRoomConnection([install](livekit::Room & room, livekit::RoomDelegate & delegate, const LiveKitConfig &) {
      delegate.onConnectionStateChanged(room, {livekit::ConnectionState::Connected});
      return install;
    });
  ASSERT_TRUE(connection->registerRpc("first", [](const auto &) { return "first"; }));
  ASSERT_TRUE(connection->registerRpc("second", [](const auto &) { return "second"; }));
  RoomEventCallbacks callbacks;
  callbacks.on_state_changed = [](livekit::ConnectionState) { ADD_FAILURE() << "Stopped room was activated"; };
  connection->start({}, std::move(callbacks));
  ASSERT_EQ(entered->get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);

  const auto stop = [connection]() { connection->stop(); };
  test_support::DetachedTask first(stop);
  test_support::DetachedTask second(stop);
  ASSERT_TRUE(first.waitForStart(std::chrono::seconds(2)));
  ASSERT_TRUE(second.waitForStart(std::chrono::seconds(2)));
  EXPECT_FALSE(first.waitFor(std::chrono::milliseconds(50)));
  EXPECT_FALSE(second.waitFor(std::chrono::milliseconds(50)));
  // A stop that joins under the room mutex would block this probe indefinitely.
  ASSERT_TRUE(test_support::finishesWithin(std::chrono::seconds(2), [connection]() {
    EXPECT_FALSE(connection->registerRpc("during-stop", [](const auto &) { return "during-stop"; }));
  }));
  release.set_value();
  ASSERT_TRUE(first.waitFor(std::chrono::seconds(2)));
  ASSERT_TRUE(second.waitFor(std::chrono::seconds(2)));
  first.get();
  second.get();
  EXPECT_EQ(*registrations, 1);
  EXPECT_EQ(logs.countLines({"event=room_connected"}), 0U);

  const auto restarted = std::make_shared<std::promise<void>>();
  RoomEventCallbacks restart_callbacks;
  restart_callbacks.on_state_changed = [restarted](livekit::ConnectionState state) {
    EXPECT_EQ(state, livekit::ConnectionState::Connected);
    restarted->set_value();
  };
  connection->start({}, std::move(restart_callbacks));
  EXPECT_EQ(restarted->get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  ASSERT_TRUE(test_support::finishesWithin(std::chrono::seconds(2), stop));
  EXPECT_EQ(*registrations, 3);
}

TEST(RoomConnectionRpcTest, FailedHandlerCopyLeavesTheBridgeDisconnected)
{
  struct CopyState
  {
    int snapshot_copies = 0;
    bool first_copy_destroyed_unlocked = false;
    RoomConnection * connection = nullptr;
  };

  struct Handler
  {
    std::shared_ptr<CopyState> state;
    bool is_snapshot_copy = false;

    explicit Handler(std::shared_ptr<CopyState> shared_state)
    : state(std::move(shared_state))
    {}

    Handler(Handler && other) noexcept
    : state(std::move(other.state))
    , is_snapshot_copy(other.is_snapshot_copy)
    {
      other.is_snapshot_copy = false;
    }

    Handler(const Handler & other)
    : state(other.state)
    {
      if (++state->snapshot_copies == 2) {
        throw std::runtime_error("handler copy failed");
      }
      is_snapshot_copy = true;
    }

    ~Handler()
    {
      if (is_snapshot_copy && state && state->connection != nullptr) {
        // Reentering the connection proves completed copies are destroyed after unlocking mutex_.
        EXPECT_FALSE(state->connection->registerRpc("probe", [](const auto &) { return "probe"; }));
        state->first_copy_destroyed_unlocked = true;
      }
    }

    std::string operator()(const livekit::RpcInvocationData &) const
    {
      return "response";
    }
  };

  const auto copy_failure = []() {
    const auto state = std::make_shared<CopyState>();
    std::promise<void> finished;
    const auto connection =
      createRoomConnection([&](livekit::Room & room, livekit::RoomDelegate & delegate, const LiveKitConfig &) {
        finished.set_value_at_thread_exit();
        delegate.onConnectionStateChanged(room, {livekit::ConnectionState::Connected});
        return [](const std::string &, livekit::LocalParticipant::RpcHandler) {
          ADD_FAILURE() << "Failed handler reached the SDK";
        };
      });
    state->connection = connection.get();
    ASSERT_TRUE(connection->registerRpc("first", Handler{state}));
    ASSERT_TRUE(connection->registerRpc("second", Handler{state}));
    RoomEventCallbacks callbacks;
    callbacks.on_state_changed = [](livekit::ConnectionState) { ADD_FAILURE() << "Failed room was activated"; };
    connection->start({}, std::move(callbacks));
    EXPECT_EQ(finished.get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);
    connection->stop();
    EXPECT_TRUE(state->first_copy_destroyed_unlocked);
  };
  ASSERT_TRUE(test_support::finishesWithin(std::chrono::seconds(3), copy_failure));
}

TEST(RoomConnectionRpcTest, FailedRegistrationLeavesTheBridgeDisconnected)
{
  std::promise<void> finished;
  int registrations = 0;
  const auto connection =
    createRoomConnection([&](livekit::Room & room, livekit::RoomDelegate & delegate, const LiveKitConfig &) {
      delegate.onConnectionStateChanged(room, {livekit::ConnectionState::Connected});
      return [&](const std::string &, livekit::LocalParticipant::RpcHandler) {
        if (++registrations == 1) {
          finished.set_value_at_thread_exit();
          throw std::runtime_error("registration failed");
        }
      };
    });
  ASSERT_TRUE(connection->registerRpc("first", [](const auto &) { return "first"; }));
  ASSERT_TRUE(connection->registerRpc("second", [](const auto &) { return "second"; }));
  RoomEventCallbacks callbacks;
  callbacks.on_state_changed = [](livekit::ConnectionState) { ADD_FAILURE() << "Failed room was activated"; };
  connection->start({}, std::move(callbacks));
  EXPECT_EQ(finished.get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  connection->stop();
  EXPECT_EQ(registrations, 1);
}

TEST(RoomConnectionRpcTest, ThrowingRegistrationWakesConcurrentDisconnectWithoutDeadlock)
{
  const auto run_throwing_registration = []() {
    std::promise<void> registering;
    std::promise<void> resume;
    std::promise<void> finished;
    livekit::Room * room = nullptr;
    livekit::RoomDelegate * delegate = nullptr;
    int registrations = 0;
    const auto connection =
      createRoomConnection([&](livekit::Room & sdk_room, livekit::RoomDelegate & listener, const LiveKitConfig &) {
        room = &sdk_room;
        delegate = &listener;
        listener.onConnectionStateChanged(sdk_room, {livekit::ConnectionState::Connected});
        return [&](const std::string &, livekit::LocalParticipant::RpcHandler) {
          if (++registrations != 1) {
            return;
          }
          finished.set_value_at_thread_exit();
          registering.set_value();
          EXPECT_EQ(resume.get_future().wait_for(std::chrono::seconds(5)), std::future_status::ready);
          throw 42;
        };
      });
    ASSERT_TRUE(connection->registerRpc("first", [](const auto &) { return "first"; }));
    ASSERT_TRUE(connection->registerRpc("second", [](const auto &) { return "second"; }));
    RoomEventCallbacks callbacks;
    callbacks.on_state_changed = [](livekit::ConnectionState) { ADD_FAILURE() << "Failed room was activated"; };
    connection->start({}, std::move(callbacks));
    ASSERT_EQ(registering.get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);

    ASSERT_NO_FATAL_FAILURE(expectDisconnectToWaitForRegistration(*room, *delegate, resume));
    ASSERT_EQ(finished.get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);
    connection->stop();
    EXPECT_EQ(registrations, 1);
  };
  ASSERT_TRUE(test_support::finishesWithin(std::chrono::seconds(6), run_throwing_registration));
}

TEST(RoomConnectionTest, ThrowingConnectCallbackLeavesTheBridgeDisconnectedAndRetainsRoomUntilStop)
{
  std::promise<std::weak_ptr<void>> room_lifetime;
  std::promise<void> finished;
  const auto connection = createRoomConnection(
    [&](livekit::Room & sdk_room, livekit::RoomDelegate & delegate, const LiveKitConfig &) -> RegisterRpcMethod {
      auto marker = std::make_shared<int>();
      sdk_room.registerByteStreamHandler("lifetime", [marker](auto, const auto &) {});
      delegate.onConnectionStateChanged(sdk_room, {livekit::ConnectionState::Connected});
      room_lifetime.set_value(marker);
      finished.set_value_at_thread_exit();
      throw std::runtime_error("connect failed");
    });
  RoomEventCallbacks callbacks;
  callbacks.on_state_changed = [](livekit::ConnectionState) { ADD_FAILURE() << "Failed room was activated"; };
  connection->start({}, std::move(callbacks));
  auto lifetime_future = room_lifetime.get_future();
  ASSERT_EQ(lifetime_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  const auto lifetime = lifetime_future.get();
  ASSERT_EQ(finished.get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_FALSE(lifetime.expired());
  connection->stop();
  EXPECT_TRUE(lifetime.expired());
}

TEST(RoomConnectionTest, ReadinessWaitsForSdkConnectedAndDoesNotRepeatOnReconnect)
{
  test_support::ScopedLogCapture logs;
  std::promise<std::pair<livekit::Room *, livekit::RoomDelegate *>> handles;
  std::promise<void> activated;
  const auto connection =
    createRoomConnection([&](livekit::Room & sdk_room, livekit::RoomDelegate & listener, const LiveKitConfig &) {
      handles.set_value({&sdk_room, &listener});
      activated.set_value_at_thread_exit();
      return [](const std::string &, livekit::LocalParticipant::RpcHandler) {};
    });
  connection->start({}, {});
  // The connection task finishes registration before the SDK reports Connected.
  ASSERT_EQ(activated.get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  const auto [room, delegate] = handles.get_future().get();
  EXPECT_EQ(logs.countLines({"event=room_connected"}), 0U);
  delegate->onConnectionStateChanged(*room, {livekit::ConnectionState::Connected});
  EXPECT_EQ(logs.countLines({"event=room_connected"}), 1U);
  delegate->onReconnecting(*room, {});
  delegate->onReconnected(*room, {});
  connection->stop();
  EXPECT_EQ(logs.countLines({"event=room_connected"}), 1U);
}

TEST(RoomConnectionTest, TerminalRoomEosAfterActivationBlocksLateConnectedEvents)
{
  test_support::ScopedLogCapture logs;
  std::promise<void> connected;
  livekit::Room * room = nullptr;
  livekit::RoomDelegate * delegate = nullptr;
  std::vector<livekit::ConnectionState> states;
  int ready_count = 0;
  const auto connection =
    createRoomConnection([&](livekit::Room & sdk_room, livekit::RoomDelegate & listener, const LiveKitConfig &) {
      room = &sdk_room;
      delegate = &listener;
      listener.onConnectionStateChanged(sdk_room, {livekit::ConnectionState::Connected});
      return [](const std::string &, livekit::LocalParticipant::RpcHandler) {};
    });
  RoomEventCallbacks callbacks;
  callbacks.on_state_changed = [&](livekit::ConnectionState state) {
    states.push_back(state);
    if (state == livekit::ConnectionState::Connected) {
      EXPECT_EQ(logs.countLines({"event=room_connected"}), 1U);
      connected.set_value();
      // Hold the diagnostics callback open until the SDK reports the terminal event.
      EXPECT_TRUE(test_support::waitUntil([&]() { return logs.countLines({"event=room_eos"}) == 1U; }));
    }
  };
  callbacks.on_remote_tracks_ready = [&]() { ++ready_count; };
  connection->start({}, std::move(callbacks));
  ASSERT_EQ(connected.get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);

  delegate->onRoomEos(*room, {});
  delegate->onConnectionStateChanged(*room, {livekit::ConnectionState::Connected});
  delegate->onReconnected(*room, {});
  connection->stop();

  EXPECT_EQ(
    states,
    (std::vector<livekit::ConnectionState>{
      livekit::ConnectionState::Connected, livekit::ConnectionState::Disconnected}));
  EXPECT_EQ(ready_count, 1);
  EXPECT_EQ(logs.countLines({"event=room_connected"}), 1U);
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
  EXPECT_EQ(sent.get_future().wait_for(std::chrono::seconds(0)), std::future_status::ready);
}

TEST(InFlightTaskTest, ClearsReadySlotEvenIfReplacementThrows)
{
  struct ThrowingTask
  {
    ThrowingTask() = default;

    ThrowingTask(ThrowingTask &&)
    {
      throw std::runtime_error("task move failed");
    }

    ThrowingTask(const ThrowingTask &)
    {
      throw std::runtime_error("task copy failed");
    }

    void operator()() const
    {}
  };

  std::array<std::future<void>, 1> tasks;
  ASSERT_TRUE(tryStartTask(tasks, []() {}));
  ASSERT_EQ(tasks.front().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_THROW(tryStartTask(tasks, ThrowingTask{}), std::runtime_error);
  EXPECT_FALSE(tasks.front().valid());

  std::promise<void> ran;
  ASSERT_TRUE(tryStartTask(tasks, [&]() { ran.set_value(); }));
  tasks = {};
  EXPECT_EQ(ran.get_future().wait_for(std::chrono::seconds(0)), std::future_status::ready);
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
