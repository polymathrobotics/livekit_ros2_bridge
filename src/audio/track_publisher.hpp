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

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "audio/stream_spec.hpp"
#include "core/room_connection.hpp"
#include "livekit/audio_frame.h"
#include "livekit/audio_source.h"

namespace livekit_ros2_bridge::audio
{

class GStreamerStream;
struct PipelineCallbacks;

// Publishes one audio track. Every blocking LiveKit call (source creation, publish, capture,
// unpublish) runs on a thread of the connection's blocking-call runner, never on the GStreamer
// streaming thread or in close(), so a stuck call cannot hold up a pipeline stop or a caller.
class TrackPublisher final
{
public:
  // Backoff before a capture retries the publish after a LiveKit publish failure.
  static constexpr std::chrono::milliseconds kDefaultPublishRetryInterval{250};
  // Longest audio that may wait behind a running capture; the oldest frames are dropped beyond it.
  static constexpr std::chrono::milliseconds kMaxQueuedAudioDuration{100};

  // Test seams; an empty member selects the production behaviour.
  struct Seams
  {
    // Hands one frame to the source; the default calls AudioSource::captureFrame.
    std::function<void(livekit::AudioSource & source, const livekit::AudioFrame & frame)> capture_frame;
    // Clock for the publish retry backoff and the log throttle.
    std::function<std::chrono::steady_clock::time_point()> now;
  };

  static std::shared_ptr<TrackPublisher> create(
    RoomConnection & connection,
    StreamSpec spec,
    std::chrono::milliseconds publish_retry_interval = kDefaultPublishRetryInterval,
    Seams seams = {});

  // Does not start a GStreamer input stream.
  TrackPublisher(
    RoomConnection & connection,
    StreamSpec spec,
    std::chrono::milliseconds publish_retry_interval = kDefaultPublishRetryInterval,
    Seams seams = {});

  // Does not wait for any SDK call: it stops the stream and hands the unpublish to the runner.
  ~TrackPublisher();

  TrackPublisher(const TrackPublisher &) = delete;
  TrackPublisher & operator=(const TrackPublisher &) = delete;
  TrackPublisher(TrackPublisher &&) = delete;
  TrackPublisher & operator=(TrackPublisher &&) = delete;

  const StreamSpec & spec() const;

  // Runs the capture on the calling thread, SDK calls included; for tests. First frame publishes;
  // the AudioSource is created lazily from the first sample's caps. The bridge tail forces mono
  // 48 kHz, so no republish path is needed on rate or channel change. Do not mix with submitFrame().
  void capture(const livekit::AudioFrame & frame);

  // The pipeline's entry: queues the frame for the publisher's worker and returns without waiting
  // for any SDK call. Beyond kMaxQueuedAudioDuration the oldest frames are dropped. Throws the
  // failure that the capture of an earlier frame left behind, so the pipeline's failure path runs.
  void submitFrame(livekit::AudioFrame frame);

  // Frames dropped because the queue held too much audio or the runner refused to run them.
  std::size_t droppedFrameCount() const;

private:
  friend class GStreamerStream;
  friend struct TrackPublisherTestAccess;
  class Core;

  // May be invoked from GStreamer or LiveKit worker threads after close() starts.
  void onSampleUnpackFailed(const std::string & error);
  void onCaptureFailed(const std::string & error);
  void onRestartFailed(const std::string & error);

  PipelineCallbacks makePipelineCallbacks(
    std::function<bool()> is_shutdown, std::function<void(const std::string & reason)> on_failed);

  // Worker tasks keep the core alive after this object is gone.
  std::shared_ptr<Core> core_;
};

}  // namespace livekit_ros2_bridge::audio
