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

#include "core/room_connection.hpp"

#include <array>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "livekit/data_stream.h"
#include "livekit/data_track_error.h"
#include "livekit/livekit.h"
#include "livekit/local_audio_track.h"
#include "livekit/local_data_track.h"
#include "livekit/local_participant.h"
#include "livekit/local_video_track.h"
#include "livekit/remote_participant.h"
#include "livekit/remote_track_publication.h"
#include "livekit/room_delegate.h"
#include "livekit/room_event_types.h"
#include "livekit/rpc_error.h"
#include "livekit/video_source.h"
#include "protocol/constants.hpp"
#include "rclcpp/logging.hpp"
#include "utils/log_event.hpp"
#include "utils/scope_exit.hpp"
#include "utils/try_start_task.hpp"

namespace livekit_ros2_bridge
{

namespace
{

const auto kLogger = rclcpp::get_logger("livekit_ros2_bridge.room_connection");
constexpr char kLocalParticipantUnavailable[] = "LiveKit local participant unavailable.";

struct ParticipantRef
{
  std::shared_ptr<livekit::Room> room;
  std::shared_ptr<livekit::LocalParticipant> participant;
  std::uint64_t room_generation = 0;
};

// The room whose event callback is running on this thread, or null. The SDK changes remote
// participants' publication maps only while handling room events, one at a time, so those maps are
// safe to read only from inside such a callback.
thread_local livekit::Room * current_event_room = nullptr;

// Marks this thread as inside a room-event callback for `room` until destroyed.
class RoomEventScope
{
public:
  explicit RoomEventScope(livekit::Room & room)
  : previous_room_(current_event_room)
  {
    current_event_room = &room;
  }

  ~RoomEventScope()
  {
    current_event_room = previous_room_;
  }

  RoomEventScope(const RoomEventScope &) = delete;
  RoomEventScope & operator=(const RoomEventScope &) = delete;

private:
  livekit::Room * previous_room_;
};

// The bridge follows the SDK's state once the room is activated and is Disconnected before that, so
// it never reports Connected while RPCs are unregistered.
livekit::ConnectionState bridgeConnectionState(livekit::ConnectionState sdk_state, bool room_activated)
{
  if (!room_activated) {
    return livekit::ConnectionState::Disconnected;
  }
  return sdk_state;
}

RemoteTrackEvent makeRemoteTrackEvent(
  const livekit::RemoteParticipant * participant,
  const std::shared_ptr<livekit::RemoteTrackPublication> & publication,
  const std::shared_ptr<livekit::Track> & track)
{
  RemoteTrackEvent remote_event;
  if (participant != nullptr) {
    remote_event.participant_identity = participant->identity();
  }
  if (publication != nullptr) {
    remote_event.track_sid = publication->sid();
    remote_event.track_name = publication->name();
    remote_event.track_kind = publication->kind();
  }
  if (track == nullptr) {
    return remote_event;
  }
  if (remote_event.track_sid.empty()) {
    remote_event.track_sid = track->sid();
    remote_event.track_kind = track->kind();
  }
  remote_event.track = track;
  return remote_event;
}

std::shared_ptr<livekit::RemoteTrackPublication> findRemotePublication(
  const livekit::Room & room, const std::string & participant_identity, const std::string & track_sid)
{
  const auto participant = room.remoteParticipant(participant_identity).lock();
  if (participant == nullptr) {
    return nullptr;
  }
  const auto & publications = participant->trackPublications();
  const auto publication = publications.find(track_sid);
  if (publication == publications.end()) {
    return nullptr;
  }
  return publication->second;
}

class SdkRoomConnection final : public RoomConnection, private livekit::RoomDelegate
{
public:
  explicit SdkRoomConnection(ConnectRoom connect_room = connectSdkRoom, SendByteStream send_byte_stream = {})
  : connect_room_(std::move(connect_room))
  , send_byte_stream_(std::move(send_byte_stream))
  {
    if (!connect_room_) {
      throw std::invalid_argument("Room connection callback must not be empty.");
    }
  }

  ~SdkRoomConnection() override
  {
    stop();
  }

  void start(LiveKitConfig config, RoomEventCallbacks callbacks) override
  {
    RoomEventCallbacks abandoned_callbacks;
    std::lock_guard<std::mutex> lock(mutex_);
    if (connect_task_.joinable() || stopping_) {
      return;
    }

    config_ = std::move(config);
    callbacks_ = std::move(callbacks);
    cancel_connect_ = false;
    readiness_logged_ = false;
    state_ = livekit::ConnectionState::Disconnected;
    try {
      connect_task_ = std::thread([this]() { run(); });
    } catch (...) {
      abandoned_callbacks = std::move(callbacks_);
      throw;
    }
  }

  void stop() override
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!connect_task_.joinable()) {
      // Another caller may have taken the task to join it.
      stopped_.wait(lock, [this]() { return !stopping_; });
      return;
    }
    stopping_ = true;
    cancel_connect_ = true;
    auto task = std::move(connect_task_);
    lock.unlock();

    ScopeExit finish_stop([&]() {
      std::lock_guard<std::mutex> finish_lock(mutex_);
      stopping_ = false;
      stopped_.notify_all();
    });

    // Join outside mutex_; the connection task may reacquire it before exit.
    task.join();

    // Disconnect first to close admission and unblock writers waiting on the data channel; this
    // cleanup runs after detachRoom() even if detachRoom() throws.
    const ScopeExit teardown([this]() {
      // Close admission in case detachRoom() threw early, then move out pending echo writers so
      // concurrent callers reject immediately while we join them with the room and SDK still alive.
      std::array<std::future<void>, kMaxConcurrentByteStreams> tasks;
      {
        std::lock_guard<std::mutex> lock(byte_stream_tasks_mutex_);
        byte_stream_room_generation_ = 0;
        tasks = std::move(byte_stream_tasks_);
      }
      tasks = {};

      bool should_shutdown = false;
      {
        RoomEventCallbacks callbacks;
        std::lock_guard<std::mutex> clear_lock(mutex_);
        callbacks = std::move(callbacks_);
        should_shutdown = sdk_initialized_;
        sdk_initialized_ = false;
      }
      if (should_shutdown) {
        try {
          livekit::shutdown();
        } catch (...) {
          try {
            LogEvent(kLogger, "sdk_shutdown_failed").fieldException("error", std::current_exception()).error();
          } catch (...) {
          }
        }
      }

      // Destroy the detached room only after livekit::shutdown() has drained SDK listeners.
      detached_room_.reset();
    });

    detachRoom();
  }

  bool registerRpc(const std::string & method, livekit::LocalParticipant::RpcHandler handler) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (connect_task_.joinable() || stopping_) {
      return false;
    }
    rpc_handlers_[method].swap(handler);
    return true;
  }

  void unregisterRpc(const std::string & method) override
  {
    decltype(rpc_handlers_)::node_type removed;
    std::lock_guard<std::mutex> lock(mutex_);
    // LiveKit dispatch reads its method map without synchronizing with unregisterRpcMethod().
    // The router has closed admission, so leave SDK-owned handlers in place until room teardown.
    removed = rpc_handlers_.extract(method);
    if (!removed.empty()) {
      cancel_connect_ = true;
    }
  }

  void publishData(
    const std::vector<std::uint8_t> & payload,
    bool reliable,
    const std::vector<std::string> & destination_identities,
    const std::string & topic) override
  {
    const auto ref = participantRef();
    if (ref.participant == nullptr) {
      throw std::runtime_error(kLocalParticipantUnavailable);
    }
    ref.participant->publishData(payload, reliable, destination_identities, topic);
  }

  std::shared_ptr<livekit::LocalDataTrack> publishDataTrack(const std::string & name) override
  {
    const auto ref = participantRef();
    if (ref.participant == nullptr) {
      LogEvent(kLogger, "data_track_publish_failed")
        .fieldOr("track_name", name)
        .field("reason", "local_participant_unavailable")
        .warn();
      throw std::runtime_error(kLocalParticipantUnavailable);
    }

    auto result = ref.participant->publishDataTrack(name);
    if (!result) {
      const auto & error = result.error();
      LogEvent(kLogger, "data_track_publish_failed")
        .fieldOr("track_name", name)
        .fieldEnum("sdk_error_code", error.code)
        .fieldOrQuoted("error", error.message)
        .warn();
      throw std::runtime_error("Failed to publish data track '" + name + "': " + result.error().message);
    }

    auto track = result.value();
    if (track == nullptr) {
      LogEvent(kLogger, "data_track_publish_failed").fieldOr("track_name", name).field("reason", "null_track").warn();
      throw std::runtime_error("LiveKit returned a null data track.");
    }

    const auto & info = track->info();
    LogEvent(kLogger, "data_track_published").fieldOr("track_name", info.name).fieldOr("track_sid", info.sid).info();
    return track;
  }

  livekit::Result<void, livekit::LocalDataTrackTryPushError> tryPushDataTrack(
    const std::shared_ptr<livekit::LocalDataTrack> & track, const livekit::DataTrackFrame & frame) override
  {
    return track->tryPush(frame);
  }

  void unpublishDataTrack(const std::shared_ptr<livekit::LocalDataTrack> & track) override
  {
    if (track == nullptr) {
      return;
    }

    // Keep this room alive without blocking stop() on the SDK call.
    const auto ref = participantRef();
    if (ref.participant == nullptr) {
      return;
    }
    const auto & info = track->info();
    try {
      ref.participant->unpublishDataTrack(track);
    } catch (...) {
      LogEvent(kLogger, "data_track_unpublish_failed")
        .fieldOr("track_name", info.name)
        .fieldOr("track_sid", info.sid)
        .fieldException("error", std::current_exception())
        .warn();
      throw;
    }
    LogEvent(kLogger, "data_track_unpublished").fieldOr("track_name", info.name).fieldOr("track_sid", info.sid).info();
  }

  std::shared_ptr<livekit::LocalVideoTrack> publishVideoTrack(
    const std::string & name,
    const std::shared_ptr<livekit::VideoSource> & source,
    const livekit::TrackPublishOptions & options) override
  {
    if (name.empty()) {
      throw std::invalid_argument("Video track name is required.");
    }
    if (source == nullptr) {
      throw std::invalid_argument("Video source is required.");
    }

    const auto ref = participantRef();
    if (ref.participant == nullptr) {
      throw std::runtime_error(kLocalParticipantUnavailable);
    }

    try {
      auto track = livekit::LocalVideoTrack::createLocalVideoTrack(name, source);
      if (track == nullptr) {
        throw std::runtime_error("Failed to publish video track '" + name + "'.");
      }

      livekit::TrackPublishOptions publish_options = options;
      publish_options.source = livekit::TrackSource::SOURCE_CAMERA;
      ref.participant->publishTrack(track, publish_options);

      const auto publication = track->publication();
      if (publication == nullptr) {
        throw std::runtime_error("Failed to publish video track '" + name + "'.");
      }

      LogEvent(kLogger, "video_track_published")
        .fieldOr("track_sid", publication->sid())
        .fieldOr("track_name", publication->name())
        .info();

      recordTrackIfCurrent(name, track, ref.room_generation);
      return track;
    } catch (...) {
      LogEvent(kLogger, "video_track_publish_failed")
        .fieldOr("track_name", name)
        .field("track_width", source->width())
        .field("track_height", source->height())
        .fieldException("error", std::current_exception())
        .warn();
      throw;
    }
  }

  void unpublishVideoTrack(const std::shared_ptr<livekit::LocalVideoTrack> & track) override
  {
    if (track == nullptr) {
      return;
    }

    const std::string & name = track->name();
    try {
      unpublishVideoTrackIfCurrent(track);
    } catch (...) {
      try {
        LogEvent(kLogger, "video_track_unpublish_failed")
          .field("track_name", name)
          .fieldOr("track_sid", track->sid())
          .fieldException("error", std::current_exception())
          .warn();
      } catch (...) {
      }
    }
  }

  std::shared_ptr<livekit::LocalAudioTrack> publishAudioTrack(
    const std::string & name,
    const std::shared_ptr<livekit::AudioSource> & source,
    const livekit::TrackPublishOptions & options) override
  {
    if (name.empty()) {
      throw std::invalid_argument("Audio track name is required.");
    }
    if (source == nullptr) {
      throw std::invalid_argument("Audio source is required.");
    }

    const auto ref = participantRef();
    if (ref.participant == nullptr) {
      throw std::runtime_error(kLocalParticipantUnavailable);
    }

    try {
      auto track = livekit::LocalAudioTrack::createLocalAudioTrack(name, source);
      if (track == nullptr) {
        throw std::runtime_error("Failed to publish audio track '" + name + "'.");
      }

      livekit::TrackPublishOptions publish_options = options;
      publish_options.source = livekit::TrackSource::SOURCE_MICROPHONE;
      ref.participant->publishTrack(track, publish_options);

      const auto publication = track->publication();
      if (publication == nullptr) {
        throw std::runtime_error("Failed to publish audio track '" + name + "'.");
      }

      LogEvent(kLogger, "audio_track_published")
        .fieldOr("track_sid", publication->sid())
        .fieldOr("track_name", publication->name())
        .info();

      recordAudioTrackIfCurrent(name, track, ref.room_generation);
      return track;
    } catch (...) {
      LogEvent(kLogger, "audio_track_publish_failed")
        .fieldOr("track_name", name)
        .field("track_sample_rate", source->sampleRate())
        .field("track_channels", source->numChannels())
        .fieldException("error", std::current_exception())
        .warn();
      throw;
    }
  }

  void unpublishAudioTrack(const std::shared_ptr<livekit::LocalAudioTrack> & track) override
  {
    if (track == nullptr) {
      return;
    }

    const std::string & name = track->name();
    try {
      unpublishAudioTrackIfCurrent(track);
    } catch (...) {
      try {
        LogEvent(kLogger, "audio_track_unpublish_failed")
          .field("track_name", name)
          .fieldOr("track_sid", track->sid())
          .fieldException("error", std::current_exception())
          .warn();
      } catch (...) {
      }
    }
  }

  bool subscribeRemoteTrack(const std::string & participant_identity, const std::string & track_sid) override
  {
    if (participant_identity.empty() || track_sid.empty()) {
      return false;
    }
    if (current_event_room == nullptr) {
      LogEvent(kLogger, "remote_track_subscribe_failed")
        .field("reason", "outside_room_event")
        .fieldOr("participant_identity", participant_identity)
        .fieldOr("track_sid", track_sid)
        .error();
      return false;
    }

    const auto publication = findRemotePublication(*current_event_room, participant_identity, track_sid);
    if (publication == nullptr) {
      LogEvent(kLogger, "remote_track_subscribe_failed")
        .field("reason", "publication_unavailable")
        .fieldOr("participant_identity", participant_identity)
        .fieldOr("track_sid", track_sid)
        .warn();
      return false;
    }
    if (publication->subscribed()) {
      return true;
    }

    // setSubscribed() is a blocking FFI request; never hold mutex_ across it.
    try {
      publication->setSubscribed(true);
    } catch (const std::exception & exception) {
      LogEvent(kLogger, "remote_track_subscribe_failed")
        .fieldOr("participant_identity", participant_identity)
        .fieldOr("track_sid", track_sid)
        .fieldQuoted("error", exception.what())
        .warn();
      return false;
    }
    return true;
  }

  std::vector<RoomConnection::RemoteTrackSnapshotEntry> remoteTrackSnapshot() override
  {
    std::vector<RoomConnection::RemoteTrackSnapshotEntry> entries;
    if (current_event_room == nullptr) {
      LogEvent(kLogger, "remote_track_snapshot_failed").field("reason", "outside_room_event").error();
      return entries;
    }

    for (const auto & remote_handle : current_event_room->remoteParticipants()) {
      const auto participant = remote_handle.lock();
      if (participant == nullptr) {
        continue;
      }
      for (const auto & [track_sid, publication] : participant->trackPublications()) {
        if (publication == nullptr || track_sid.empty()) {
          continue;
        }
        entries.push_back(RoomConnection::RemoteTrackSnapshotEntry{
          participant->identity(), track_sid, publication->name(), publication->kind(), publication->subscribed()});
      }
    }
    return entries;
  }

  void sendByteStream(
    const std::string & topic,
    const std::string & name,
    const std::string & content_type,
    std::shared_ptr<const std::vector<std::uint8_t>> payload,
    const std::string & destination_identity) override
  {
    // Defend the interface: callers dispatch only when a cached value exists, so a null buffer is a
    // caller bug. Reject it before spawning a thread, and as an invalid argument (not a silent skip)
    // so the caller can't mistake "nothing sent" for a successful send.
    if (payload == nullptr) {
      throw std::invalid_argument("Byte-stream payload is required.");
    }

    std::shared_ptr<livekit::Room> room;
    std::uint64_t room_generation = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stopping_ || state_ == livekit::ConnectionState::Disconnected || !canSendByteStreamLocked()) {
        throw std::runtime_error(kLocalParticipantUnavailable);
      }
      room = room_;
      room_generation = room_generation_;
    }

    auto send = [room = std::move(room),
                 sender = send_byte_stream_,
                 topic,
                 name,
                 content_type,
                 payload = std::move(payload),
                 destination_identity]() {
      try {
        if (sender) {
          sender(room, topic, name, content_type, payload, destination_identity);
          return;
        }

        auto participant = lockedLocalParticipant(room);
        if (participant == nullptr) {
          LogEvent(kLogger, "byte_stream_send_skipped")
            .field("topic", topic)
            .field("reason", "local_participant_unavailable")
            .warn();
          return;
        }

        livekit::ByteStreamWriter writer(
          *participant, name, topic, {}, "", payload->size(), content_type, {destination_identity});
        try {
          writer.write(*payload);
          writer.close();
        } catch (...) {
          // The writer does not close on destruction; an unterminated stream leaves the remote
          // reader waiting forever, so close with a reason before letting the boundary below log it.
          try {
            writer.close("send failed");
          } catch (...) {
          }
          throw;
        }
      } catch (...) {
        LogEvent(kLogger, "byte_stream_send_failed")
          .field("topic", topic)
          .field("destination_identity", destination_identity)
          .fieldException("error", std::current_exception())
          .warn();
      }
    };

    // Serialize admission with detachRoom() without holding mutex_ across task join/spawn. The
    // writer can block indefinitely, so run it outside the RPC handler and keep the SDK alive
    // until it returns.
    std::lock_guard<std::mutex> lock(byte_stream_tasks_mutex_);
    if (byte_stream_room_generation_ == 0U || byte_stream_room_generation_ != room_generation) {
      throw std::runtime_error(kLocalParticipantUnavailable);
    }
    if (!tryStartTask(byte_stream_tasks_, std::move(send))) {
      throw std::runtime_error("Too many byte-stream sends in flight.");
    }
  }

private:
  // Requires mutex_ to be held (or to be passed a room snapshotted under it).
  static std::shared_ptr<livekit::LocalParticipant> lockedLocalParticipant(const std::shared_ptr<livekit::Room> & room)
  {
    return room == nullptr ? std::shared_ptr<livekit::LocalParticipant>{} : room->localParticipant().lock();
  }

  // Requires mutex_ to be held.
  bool canSendByteStreamLocked() const
  {
    return send_byte_stream_ ? room_ != nullptr : lockedLocalParticipant(room_) != nullptr;
  }

  ParticipantRef participantRef() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ParticipantRef ref;
    ref.room = room_;
    ref.room_generation = room_generation_;
    if (state_ != livekit::ConnectionState::Disconnected) {
      ref.participant = lockedLocalParticipant(ref.room);
    }
    return ref;
  }

  void unpublishVideoTrackIfCurrent(const std::shared_ptr<livekit::LocalVideoTrack> & track)
  {
    std::uint64_t room_generation = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto it = track_room_generations_.find(track.get());
      if (it == track_room_generations_.end()) {
        return;
      }

      room_generation = it->second;
      track_room_generations_.erase(it);
    }

    const auto publication = track->publication();
    if (publication == nullptr) {
      return;
    }

    auto ref = participantRef();
    if (ref.participant == nullptr) {
      return;
    }
    if (ref.room_generation != room_generation) {
      return;
    }

    ref.participant->unpublishTrack(publication->sid());
    LogEvent(kLogger, "video_track_unpublished")
      .fieldOr("track_name", publication->name())
      .fieldOr("track_sid", publication->sid())
      .info();
  }

  void recordTrackIfCurrent(
    const std::string & name, const std::shared_ptr<livekit::LocalVideoTrack> & track, std::uint64_t room_generation)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (room_generation != room_generation_) {
      // The room changed while publishTrack() was in flight; leave this stale track untracked.
      LogEvent(kLogger, "video_track_publish_stale")
        .field("track_name", name)
        .fieldOr("track_sid", track->sid())
        .warn();
      return;
    }
    track_room_generations_[track.get()] = room_generation;
  }

  void unpublishAudioTrackIfCurrent(const std::shared_ptr<livekit::LocalAudioTrack> & track)
  {
    std::uint64_t room_generation = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto it = audio_track_room_generations_.find(track.get());
      if (it == audio_track_room_generations_.end()) {
        return;
      }

      room_generation = it->second;
      audio_track_room_generations_.erase(it);
    }

    const auto publication = track->publication();
    if (publication == nullptr) {
      return;
    }

    auto ref = participantRef();
    if (ref.participant == nullptr) {
      return;
    }
    if (ref.room_generation != room_generation) {
      return;
    }

    ref.participant->unpublishTrack(publication->sid());
    LogEvent(kLogger, "audio_track_unpublished")
      .fieldOr("track_name", publication->name())
      .fieldOr("track_sid", publication->sid())
      .info();
  }

  void recordAudioTrackIfCurrent(
    const std::string & name, const std::shared_ptr<livekit::LocalAudioTrack> & track, std::uint64_t room_generation)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (room_generation != room_generation_) {
      // The room changed while publishTrack() was in flight; leave this stale track untracked.
      LogEvent(kLogger, "audio_track_publish_stale")
        .field("track_name", name)
        .fieldOr("track_sid", track->sid())
        .warn();
      return;
    }
    audio_track_room_generations_[track.get()] = room_generation;
  }

  void run()
  {
    bool initialized = false;
    try {
      initialized = livekit::initialize();
    } catch (...) {
      LogEvent(kLogger, "livekit_initialize_failed").fieldException("error", std::current_exception()).error();
      return;
    }
    if (!initialized) {
      LogEvent(kLogger, "livekit_initialize_failed").error();
      return;
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      sdk_initialized_ = true;
      if (cancel_connect_) {
        return;
      }
    }
    try {
      connect();
    } catch (...) {
      LogEvent(kLogger, "room_connect_failed")
        .field("reason", "exception")
        .fieldException("error", std::current_exception())
        .error();
    }
  }

  void connect()
  {
    auto room = std::make_shared<livekit::Room>();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (cancel_connect_) {
        return;
      }
      // SDK events may arrive before registration finishes.
      event_room_ = room.get();
      sdk_state_ = livekit::ConnectionState::Disconnected;
    }

    bool activated = false;
    try {
      const auto register_method = connect_room_(*room, *this, config_);
      if (register_method) {
        activated = activateRoom(room, register_method);
      }
    } catch (...) {
      LogEvent(kLogger, "room_connect_failed")
        .field("reason", "exception")
        .fieldOr("url", config_.url)
        .field("token_present", !config_.access_token.empty())
        .fieldException("error", std::current_exception())
        .error();
    }
    if (!activated) {
      detachRoom(std::move(room));
      return;
    }

    // Reports Connected now if the SDK's Connected already arrived; otherwise that event will.
    reportBridgeState();
  }

  static void logRoomConnected(const livekit::Room & room, const std::string & url)
  {
    // The SDK may have assigned the room SID while registration was in progress.
    livekit::RoomInfoData room_info;
    try {
      room_info = room.roomInfo();
    } catch (...) {
      LogEvent(kLogger, "room_info_failed").fieldException("error", std::current_exception()).warn();
    }
    LogEvent(kLogger, "room_connected")
      .fieldOr("url", url)
      .fieldOr("room_sid", room_info.sid)
      .fieldOr("room_name", room_info.name)
      .info();
  }

  static RegisterRpcMethod connectSdkRoom(
    livekit::Room & room, livekit::RoomDelegate & delegate, const LiveKitConfig & config)
  {
    room.setDelegate(&delegate);

    // The bridge subscribes only to tracks it names; room-wide media
    // reception was never a contract. Track events still arrive for publications
    // the bridge deliberately subscribes to.
    livekit::RoomOptions options;
    options.auto_subscribe = false;

    if (!room.connect(config.url, config.access_token, options)) {
      LogEvent(kLogger, "room_connect_failed")
        .field("reason", "connect_returned_false")
        .fieldOr("url", config.url)
        .field("token_present", !config.access_token.empty())
        .error();
      return {};
    }

    if (room.localParticipant().expired()) {
      LogEvent(kLogger, "room_connect_failed")
        .field("reason", "local_participant_unavailable")
        .fieldOr("url", config.url)
        .field("token_present", !config.access_token.empty())
        .error();
      return {};
    }

    return [&room](const std::string & method, livekit::LocalParticipant::RpcHandler handler) {
      // EOS removes the participant and clears its handlers before notifying the delegate.
      const auto participant = room.localParticipant().lock();
      if (participant == nullptr) {
        throw std::runtime_error(kLocalParticipantUnavailable);
      }
      participant->registerRpcMethod(method, std::move(handler));
    };
  }

  bool activateRoom(const std::shared_ptr<livekit::Room> & room, const RegisterRpcMethod & register_method)
  {
    // Keep completed copies alive until after unlocking, even if a later handler throws.
    std::vector<std::pair<std::string, livekit::LocalParticipant::RpcHandler>> handlers;
    std::unique_lock<std::mutex> lock(mutex_);
    if (cancel_connect_) {
      return false;
    }
    // Shutdown can erase saved handlers while the SDK is blocked. Only the connection task
    // writes the SDK method table, and stop() joins it before tearing down the room.
    try {
      handlers.reserve(rpc_handlers_.size());
      for (const auto & [method, handler] : rpc_handlers_) {
        handlers.emplace_back(method, handler);
      }
    } catch (...) {
      lock.unlock();
      LogEvent(kLogger, "rpc_handler_snapshot_failed").fieldException("error", std::current_exception()).error();
      return false;
    }
    for (auto & [method, handler] : handlers) {
      registering_thread_ = std::this_thread::get_id();
      lock.unlock();
      bool registered = false;
      {
        ScopeExit finish_registration([&]() {
          lock.lock();
          registering_thread_ = {};
          registration_done_.notify_all();
        });
        registered = registerRpcWithSdk(register_method, method, std::move(handler));
      }
      if (!registered || cancel_connect_) {
        return false;
      }
    }
    const std::uint64_t generation = ++room_generation_;
    lock.unlock();
    {
      std::lock_guard<std::mutex> byte_stream_lock(byte_stream_tasks_mutex_);
      byte_stream_room_generation_ = generation;
    }
    lock.lock();
    if (cancel_connect_) {
      return false;
    }
    room_ = room;
    return true;
  }

  // Called by the connection task with a room that failed activation, or by stop() after joining it.
  void detachRoom(std::shared_ptr<livekit::Room> room = {})
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (room_ != nullptr) {
        room = std::move(room_);
        ++room_generation_;
      }
      // Old-room tracks must not unpublish from the replacement room.
      track_room_generations_.clear();
      audio_track_room_generations_.clear();
      event_room_ = nullptr;
      sdk_state_ = livekit::ConnectionState::Disconnected;
      state_ = livekit::ConnectionState::Disconnected;
    }

    {
      std::lock_guard<std::mutex> lock(byte_stream_tasks_mutex_);
      byte_stream_room_generation_ = 0;
    }

    if (room != nullptr) {
      // If end-of-stream cleanup already claimed the room, disconnect() is a no-op even while
      // the SDK listener is still using it. Keep the room until SDK shutdown drains listeners.
      detached_room_ = std::move(room);
      try {
        detached_room_->setDelegate(nullptr);
        (void)detached_room_->disconnect();
      } catch (...) {
        try {
          LogEvent(kLogger, "room_disconnect_failed").fieldException("error", std::current_exception()).warn();
        } catch (...) {
        }
      }
    }
  }

  // Applies an SDK connection event from `room`; events from any room but the current one are
  // ignored. Entering Connected fires on_remote_tracks_ready in this same callback, before the SDK
  // can deliver a later track event, so catching up and forwarding new publishes cannot interleave.
  void updateSdkState(livekit::Room & room, livekit::ConnectionState sdk_state)
  {
    const RoomEventScope scope(room);
    std::function<void()> ready_callback;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (&room != event_room_) {
        return;
      }
      // Disconnected and RoomEos are terminal for a Room instance, including before activation.
      if (sdk_state == livekit::ConnectionState::Disconnected) {
        cancel_connect_ = true;
        event_room_ = nullptr;
      }
      if (sdk_state_ == sdk_state) {
        return;
      }
      sdk_state_ = sdk_state;
      if (sdk_state == livekit::ConnectionState::Connected) {
        ready_callback = callbacks_.on_remote_tracks_ready;
      }
    }

    reportBridgeState();
    if (ready_callback) {
      ready_callback();
    }
  }

  // Reports a change in the bridge state derived from sdk_state_ and the active room. The connect
  // thread and the SDK thread both report, so state_report_mutex_ keeps their reports in order.
  void reportBridgeState()
  {
    const std::lock_guard<std::mutex> report_lock(state_report_mutex_);
    std::function<void(livekit::ConnectionState)> callback;
    livekit::ConnectionState state = livekit::ConnectionState::Disconnected;
    std::shared_ptr<livekit::Room> first_connection;
    std::string url;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      state = bridgeConnectionState(sdk_state_, room_ != nullptr);
      if (state_ == state) {
        return;
      }
      if (state == livekit::ConnectionState::Connected && !readiness_logged_) {
        if (cancel_connect_) {
          return;
        }
        first_connection = room_;
        url = config_.url;
        readiness_logged_ = true;
      }
      state_ = state;
      callback = callbacks_.on_state_changed;
    }

    // Readiness belongs to the first Connected transition, before diagnostics can block.
    if (first_connection) {
      logRoomConnected(*first_connection, url);
    }
    if (callback) {
      try {
        callback(state);
      } catch (...) {
        LogEvent(kLogger, "connection_state_notification_failed")
          .fieldEnum("state", state)
          .fieldException("error", std::current_exception())
          .warn();
      }
    }
  }

  // Copies the callback under mutex_: stop() reassigns callbacks_ under it, and the SDK does not wait
  // for an in-flight delegate call when the delegate is detached. Returns an empty callback for events
  // from a stale room, while the SDK is Disconnected, or (with `connected_only`) while it is not
  // Connected. Gating on the SDK state keeps events that arrive before activation.
  template <typename CallbackT>
  CallbackT currentCallback(
    const livekit::Room & room, CallbackT RoomEventCallbacks::* callback_member, bool connected_only) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (&room != event_room_ || sdk_state_ == livekit::ConnectionState::Disconnected) {
      return {};
    }
    if (connected_only && sdk_state_ != livekit::ConnectionState::Connected) {
      return {};
    }
    return callbacks_.*callback_member;
  }

  void forwardRemoteTrackEvent(
    const livekit::Room & room,
    std::function<void(const RemoteTrackEvent &)> RoomEventCallbacks::* callback_member,
    const RemoteTrackEvent & remote_event)
  {
    const auto callback = currentCallback(room, callback_member, false);
    if (callback) {
      callback(remote_event);
    }
  }

  // Forwarded only while the SDK is Connected, since SDK reconnects suppress transient disconnects.
  void onParticipantDisconnected(livekit::Room & room, const livekit::ParticipantDisconnectedEvent & event) override
  {
    const RoomEventScope scope(room);
    if (event.participant == nullptr || event.participant->identity().empty()) {
      return;
    }
    const auto callback = currentCallback(room, &RoomEventCallbacks::on_participant_disconnected, true);
    if (callback) {
      callback(event);
    }
  }

  // Forwarded only while the SDK is Connected: the on_remote_tracks_ready snapshot covers anything
  // published before it, including the tracks a full restart re-announces while Reconnecting.
  void onTrackPublished(livekit::Room & room, const livekit::TrackPublishedEvent & event) override
  {
    const RoomEventScope scope(room);
    if (event.participant == nullptr) {
      return;
    }
    const auto callback = currentCallback(room, &RoomEventCallbacks::on_remote_track_published, true);
    if (!callback) {
      return;
    }

    if (event.publication != nullptr && !event.publication->sid().empty()) {
      callback(makeRemoteTrackEvent(event.participant, event.publication, nullptr));
      return;
    }

    // SDK v1.6.0 kTrackPublished moves the publication into the participant's map and then hands the
    // delegate the moved-from (null) pointer. Announce all of the participant's publications instead;
    // subscribers match by name and skip tracks already subscribed.
    std::vector<RemoteTrackEvent> announced;
    for (const auto & [track_sid, publication] : event.participant->trackPublications()) {
      if (publication == nullptr || track_sid.empty()) {
        continue;
      }
      announced.push_back(makeRemoteTrackEvent(event.participant, publication, nullptr));
    }
    for (const auto & remote_event : announced) {
      callback(remote_event);
    }
  }

  void onTrackUnpublished(livekit::Room & room, const livekit::TrackUnpublishedEvent & event) override
  {
    const RoomEventScope scope(room);
    forwardRemoteTrackEvent(
      room,
      &RoomEventCallbacks::on_remote_track_unpublished,
      makeRemoteTrackEvent(event.participant, event.publication, nullptr));
  }

  void onTrackSubscribed(livekit::Room & room, const livekit::TrackSubscribedEvent & event) override
  {
    const RoomEventScope scope(room);
    forwardRemoteTrackEvent(
      room,
      &RoomEventCallbacks::on_remote_track_subscribed,
      makeRemoteTrackEvent(event.participant, event.publication, event.track));
  }

  void onTrackUnsubscribed(livekit::Room & room, const livekit::TrackUnsubscribedEvent & event) override
  {
    const RoomEventScope scope(room);
    forwardRemoteTrackEvent(
      room,
      &RoomEventCallbacks::on_remote_track_unsubscribed,
      makeRemoteTrackEvent(event.participant, event.publication, event.track));
  }

  void onTrackSubscriptionFailed(livekit::Room & room, const livekit::TrackSubscriptionFailedEvent & event) override
  {
    const RoomEventScope scope(room);
    const auto callback = currentCallback(room, &RoomEventCallbacks::on_remote_track_subscription_failed, false);
    if (!callback) {
      return;
    }

    RemoteTrackSubscriptionFailedEvent translated;
    if (event.participant != nullptr) {
      translated.participant_identity = event.participant->identity();
    }
    translated.track_sid = event.track_sid;
    translated.error = event.error;

    callback(translated);
  }

  void onRoomSidChanged(livekit::Room & room, const livekit::RoomSidChangedEvent & event) override
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (room_.get() != &room || state_ == livekit::ConnectionState::Disconnected) {
        return;
      }
    }

    LogEvent(kLogger, "room_sid_changed").fieldOr("room_sid", event.sid).info();
  }

  void onRoomMoved(livekit::Room &, const livekit::RoomMovedEvent & event) override
  {
    LogEvent(kLogger, "room_moved").fieldOr("room_sid", event.info.sid).info();
  }

  void onUserPacketReceived(livekit::Room &, const livekit::UserDataPacketEvent & event) override
  {
    std::function<void(const livekit::UserDataPacketEvent &)> callback;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (state_ == livekit::ConnectionState::Disconnected) {
        return;
      }
      callback = callbacks_.on_user_packet_received;
    }

    if (callback) {
      callback(event);
    }
  }

  void onConnectionStateChanged(livekit::Room & room, const livekit::ConnectionStateChangedEvent & event) override
  {
    updateSdkState(room, event.state);
  }

  void onDisconnected(livekit::Room & room, const livekit::DisconnectedEvent & event) override
  {
    // LiveKit 1.13.2 delivers Disconnected before EOS. Detach before EOS can snapshot the
    // delegate: EOS removes its own listener before invoking that snapshot.
    room.setDelegate(nullptr);
    LogEvent(kLogger, "room_disconnected").fieldEnum("disconnect_reason", event.reason).warn();
    updateSdkState(room, livekit::ConnectionState::Disconnected);

    // EOS clears the participant's method table. Cancel activation first, then let the
    // current registration finish. A synchronous disconnect on the registering thread
    // is already sequenced with that call and must never wait for itself.
    std::unique_lock<std::mutex> lock(mutex_);
    if (registering_thread_ != std::this_thread::get_id()) {
      registration_done_.wait(lock, [this]() { return registering_thread_ == std::thread::id{}; });
    }
  }

  void onReconnecting(livekit::Room & room, const livekit::ReconnectingEvent &) override
  {
    LogEvent(kLogger, "room_reconnecting").fieldOr("room_sid", room.roomInfo().sid).warn();
    updateSdkState(room, livekit::ConnectionState::Reconnecting);
  }

  void onReconnected(livekit::Room & room, const livekit::ReconnectedEvent &) override
  {
    LogEvent(kLogger, "room_reconnected").fieldOr("room_sid", room.roomInfo().sid).info();
    updateSdkState(room, livekit::ConnectionState::Connected);
  }

  void onRoomEos(livekit::Room & room, const livekit::RoomEosEvent &) override
  {
    LogEvent(kLogger, "room_eos").warn();
    updateSdkState(room, livekit::ConnectionState::Disconnected);
  }

  static bool registerRpcWithSdk(
    const RegisterRpcMethod & register_method,
    const std::string & method,
    livekit::LocalParticipant::RpcHandler handler)
  {
    try {
      // LiveKit retains this callback independently of rpc_handlers_.
      register_method(
        method,
        [method,
         handler = std::move(handler)](const livekit::RpcInvocationData & invocation) -> std::optional<std::string> {
          try {
            return handler(invocation);
          } catch (const livekit::RpcError &) {
            throw;
          } catch (...) {
            LogEvent(kLogger, "rpc_request_failed")
              .field("method", method)
              .fieldOr("request_id", invocation.request_id)
              .fieldOr("requester_identity", invocation.caller_identity)
              .fieldException("error", std::current_exception())
              .error();
            throw livekit::RpcError(protocol::kInternalRpcCode, "Internal error handling RPC method");
          }
        });
    } catch (...) {
      LogEvent(kLogger, "rpc_method_registration_failed")
        .field("method", method)
        .fieldException("error", std::current_exception())
        .error();
      return false;
    }
    return true;
  }

  const ConnectRoom connect_room_;
  const SendByteStream send_byte_stream_;
  mutable std::mutex mutex_;
  std::thread connect_task_;
  static constexpr std::size_t kMaxConcurrentByteStreams = 16;
  // Never held at the same time as mutex_.
  std::mutex byte_stream_tasks_mutex_;
  std::uint64_t byte_stream_room_generation_ = 0;
  std::array<std::future<void>, kMaxConcurrentByteStreams> byte_stream_tasks_;

  // Set only after all startup RPCs have registered successfully.
  std::shared_ptr<livekit::Room> room_;
  std::shared_ptr<livekit::Room> detached_room_;
  // start() sets this before launching the connection task and cannot replace it until stop() joins it.
  LiveKitConfig config_;
  RoomEventCallbacks callbacks_;

  std::unordered_map<std::string, livekit::LocalParticipant::RpcHandler> rpc_handlers_;
  std::thread::id registering_thread_;
  std::condition_variable registration_done_;
  // Guards video unpublish against tracks published by an older room.
  std::unordered_map<const livekit::LocalVideoTrack *, std::uint64_t> track_room_generations_;
  // Guards audio unpublish against tracks published by an older room.
  std::unordered_map<const livekit::LocalAudioTrack *, std::uint64_t> audio_track_room_generations_;
  // The room whose delegate events are accepted; compared, never dereferenced.
  const livekit::Room * event_room_ = nullptr;

  std::condition_variable stopped_;
  bool stopping_ = false;
  bool cancel_connect_ = false;
  bool readiness_logged_ = false;
  bool sdk_initialized_ = false;
  std::uint64_t room_generation_ = 0;
  // The SDK's state for event_room_; gates remote-track events.
  livekit::ConnectionState sdk_state_ = livekit::ConnectionState::Disconnected;
  // The bridge state reported through on_state_changed; see bridgeConnectionState().
  livekit::ConnectionState state_ = livekit::ConnectionState::Disconnected;
  // Taken before mutex_, never while holding it.
  std::mutex state_report_mutex_;
};

}  // namespace

std::unique_ptr<RoomConnection> createRoomConnection()
{
  return std::make_unique<SdkRoomConnection>();
}

std::unique_ptr<RoomConnection> createRoomConnection(ConnectRoom connect_room, SendByteStream send_byte_stream)
{
  return std::make_unique<SdkRoomConnection>(std::move(connect_room), std::move(send_byte_stream));
}

}  // namespace livekit_ros2_bridge
