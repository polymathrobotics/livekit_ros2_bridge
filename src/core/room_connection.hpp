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

#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_set>
#include <vector>

#include "livekit/data_track_frame.h"
#include "livekit/local_participant.h"
#include "livekit/room_event_types.h"
#include "livekit/track.h"
#include "utils/blocking_call_runner.hpp"

namespace livekit
{
class LocalAudioTrack;
class LocalDataTrack;
class LocalVideoTrack;
struct LocalDataTrackTryPushError;
template <typename T, typename E>
class Result;
struct ParticipantDisconnectedEvent;
struct UserDataPacketEvent;
class VideoSource;
}  // namespace livekit

namespace livekit_ros2_bridge
{

struct LiveKitConfig
{
  std::string url;
  std::string access_token;
};

struct RoomEventCallbacks
{
  // Bridge connection state. Connected means the SDK is connected and the room is activated (RPCs
  // registered); each change is reported once, in order.
  std::function<void(livekit::ConnectionState)> on_state_changed;

  // Fires inside the SDK's Connected/Reconnected event, before any later remote-track event, so a
  // handler can catch up from remoteTrackSnapshot(). May fire before the bridge reports Connected.
  std::function<void()> on_remote_tracks_ready;

  // Runs on a connection-managed thread, not necessarily a ROS executor thread.
  std::function<void(const livekit::UserDataPacketEvent &)> on_user_packet_received;

  // SDK reconnect suppresses transient disconnects; LiveKit owns the event lifetime.
  std::function<void(const livekit::ParticipantDisconnectedEvent &)> on_participant_disconnected;

  // Remote media track events, translated out of SDK publication objects so
  // handlers never depend on publication lifetimes. Forwarded only after remote
  // tracks are ready and until the SDK disconnects; published events only while
  // it is Connected. `track` is set only on subscribed/unsubscribed events.
  std::function<void(const struct RemoteTrackEvent &)> on_remote_track_published;
  std::function<void(const struct RemoteTrackEvent &)> on_remote_track_unpublished;
  std::function<void(const struct RemoteTrackEvent &)> on_remote_track_subscribed;
  std::function<void(const struct RemoteTrackEvent &)> on_remote_track_unsubscribed;
  std::function<void(const struct RemoteTrackSubscriptionFailedEvent &)> on_remote_track_subscription_failed;
};

// Plain remote-media-track event the connection derives from SDK track events.
// `track` is the media track handle on subscribed/unsubscribed events and null
// on published/unpublished events (no media exists before subscription).
struct RemoteTrackEvent
{
  std::string participant_identity;
  std::string track_sid;
  std::string track_name;
  livekit::TrackKind track_kind = livekit::TrackKind::KIND_UNKNOWN;
  std::shared_ptr<livekit::Track> track;
};

// Plain event the connection derives from the SDK's TrackSubscriptionFailedEvent.
// Carries no publication object; the bridge reports and cleans up, never retries.
struct RemoteTrackSubscriptionFailedEvent
{
  std::string participant_identity;
  std::string track_sid;
  std::string error;
};

// Thread-safe facade around one SDK-owned room; callbacks may run on connection-managed threads.
class RoomConnection
{
public:
  virtual ~RoomConnection() = default;

  // The runner for every call that may block on the SDK, shared by all users of this connection so
  // one cap applies. Never null, and valid for as long as the connection.
  virtual std::shared_ptr<utils::BlockingCallRunner> blockingCalls() = 0;

  // Starts a background connection task. Repeated calls are ignored until stop() returns.
  virtual void start(LiveKitConfig config, RoomEventCallbacks callbacks) = 0;

  // Stops the active room and waits for the connection task to exit.
  virtual void stop() = 0;

  // A false return means active SDK registration failed; the handler remains saved for the next connection.
  virtual bool registerRpc(const std::string & method, livekit::LocalParticipant::RpcHandler handler) = 0;

  virtual bool unregisterRpc(const std::string & method) = 0;

  // Publish calls require an active local participant and may throw while disconnected.
  virtual void publishData(
    const std::vector<std::uint8_t> & payload,
    bool reliable = true,
    const std::vector<std::string> & destination_identities = {},
    const std::string & topic = {}) = 0;

  virtual std::shared_ptr<livekit::LocalDataTrack> publishDataTrack(const std::string & name) = 0;

  virtual livekit::Result<void, livekit::LocalDataTrackTryPushError> tryPushDataTrack(
    const std::shared_ptr<livekit::LocalDataTrack> & track, const livekit::DataTrackFrame & frame) = 0;

  virtual void unpublishDataTrack(const std::shared_ptr<livekit::LocalDataTrack> & track) = 0;

  // Returned video tracks carry SDK publication identity; stale-track unpublishes are no-ops.
  virtual std::shared_ptr<livekit::LocalVideoTrack> publishVideoTrack(
    const std::string & name,
    const std::shared_ptr<livekit::VideoSource> & source,
    const livekit::TrackPublishOptions & options) = 0;

  virtual void unpublishVideoTrack(const std::shared_ptr<livekit::LocalVideoTrack> & track) = 0;

  // Returned audio tracks carry SDK publication identity; stale-track unpublishes are no-ops.
  virtual std::shared_ptr<livekit::LocalAudioTrack> publishAudioTrack(
    const std::string & name,
    const std::shared_ptr<livekit::AudioSource> & source,
    const livekit::TrackPublishOptions & options) = 0;

  virtual void unpublishAudioTrack(const std::shared_ptr<livekit::LocalAudioTrack> & track) = 0;

  // subscribeRemoteTrack() and remoteTrackSnapshot() read the SDK's publication state, so they work
  // only from inside on_remote_tracks_ready or a remote-track callback; elsewhere they log and return
  // false or an empty snapshot.

  // Requests media delivery for one already-published remote track by identity. The blocking SDK
  // request runs as a runner job: true means queued or already pending for that track, and a later
  // failure is only logged. False means it was not queued; the subscriber may retry on a later event.
  virtual bool subscribeRemoteTrack(const std::string & participant_identity, const std::string & track_sid) = 0;

  // Snapshots the remote participants' media-track publications currently in the room so a
  // re-subscriber can recover state from after a (re)connect. Returns one entry per published
  // remote media track, including tracks the bridge has not subscribed to.
  struct RemoteTrackSnapshotEntry
  {
    std::string participant_identity;
    std::string track_sid;
    std::string track_name;
    livekit::TrackKind track_kind = livekit::TrackKind::KIND_UNKNOWN;
    bool subscribed = false;
  };

  virtual std::vector<RemoteTrackSnapshotEntry> remoteTrackSnapshot() = 0;

  // Queues `payload` (never copied) as a byte stream on `topic`, labelled `name`, to one participant;
  // the SDK write runs as a runner job. Throws if the payload is null, there is no local participant,
  // or the job is refused (closed runner, shared cap, or the byte-stream sub-limit).
  virtual void sendByteStream(
    const std::string & topic,
    const std::string & name,
    const std::string & content_type,
    std::shared_ptr<const std::vector<std::uint8_t>> payload,
    const std::string & destination_identity) = 0;
};

std::unique_ptr<RoomConnection> createRoomConnection();

// At most this many byte-stream sends are queued or running per connection, so one stalled client
// cannot fill the runner's cap and starve media and unpublish jobs.
inline constexpr std::size_t kMaxOutstandingByteStreamSends = 8;

// Counts the byte-stream sends a connection has queued or running; shared with the jobs, which may
// outlive the connection.
using ByteStreamSendCounter = std::atomic<std::size_t>;

using DataTrackPublishResult =
  livekit::Result<std::shared_ptr<livekit::LocalDataTrack>, livekit::PublishDataTrackError>;

// Runs one SDK data-track publish call. A direct SDK runtime_error is logged as
// data_track_publish_failed and rethrown; a returned error is left for the caller to log.
DataTrackPublishResult callDataTrackPublish(
  const std::string & track_name, const std::function<DataTrackPublishResult()> & publish_call);

// Runs `write` as a droppable runner job, counted in `outstanding` until the job is finished or
// discarded. Throws std::runtime_error, naming the reason, when it is refused.
void queueByteStreamSend(
  utils::BlockingCallRunner & runner,
  const std::shared_ptr<ByteStreamSendCounter> & outstanding,
  std::function<void()> write);

// Track sids that have a subscribe job queued or running, so a repeated request queues no duplicate.
class PendingRemoteSubscribes
{
public:
  bool contains(const std::string & track_sid) const;
  // False if the sid is already pending.
  bool tryAdd(const std::string & track_sid);
  void remove(const std::string & track_sid);

private:
  mutable std::mutex mutex_;
  std::unordered_set<std::string> track_sids_;
};

// Whether a track counts as subscribed. A track with a subscribe job pending is reported not
// subscribed without calling `read_subscribed`: the SDK writes that flag from the job.
bool remoteTrackSubscribed(
  const PendingRemoteSubscribes & pending,
  const std::string & track_sid,
  const std::function<bool()> & read_subscribed);

// Runs `subscribe` as a droppable runner job and logs its failure as remote_track_subscribe_failed.
// Returns true when queued or when `track_sid` is already pending (nothing is queued then), and
// false when the runner refuses the job.
bool queueRemoteTrackSubscribe(
  utils::BlockingCallRunner & runner,
  const std::shared_ptr<PendingRemoteSubscribes> & pending,
  const std::string & participant_identity,
  const std::string & track_sid,
  std::function<void()> subscribe);

}  // namespace livekit_ros2_bridge
