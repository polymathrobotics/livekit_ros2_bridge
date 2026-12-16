# Configuration Guide

The bridge reads ROS parameters once at node startup and builds one immutable runtime snapshot. SDK reconnect attempts reuse that snapshot. Changing parameters later does not change live behavior.

If a change affects LiveKit connection settings, access rules, QoS override matching, or video source resolution, restart the node.

## Contents

- [Reference](#reference)
  - [LiveKit auth](#livekit-auth)
  - [Watchdog](#watchdog)
  - [Diagnostics](#diagnostics)
  - [Blocking SDK calls](#blocking-sdk-calls)
  - [Service calls](#service-calls)
  - [Access rules](#access-rules)
  - [Video](#video)
    - [Defaults](#defaults)
    - [ROS topics](#ros-topics)
    - [Other video sources](#other-video-sources)
  - [Audio](#audio)
    - [Defaults](#audio-defaults)
    - [Other audio sources](#other-audio-sources)
    - [Audio output](#audio-output)
  - [QoS](#qos)
- [Common scenarios](#common-scenarios)
  - [RTSP or device inputs](#rtsp-or-device-inputs)
  - [Cameras that already encode video](#cameras-that-already-encode-video)
  - [Cab microphones](#cab-microphones)
  - [Audio output playback](#audio-output-playback)

## Reference

### LiveKit auth

| Parameter | Default | Required | Allowed values | Notes |
| --- | --- | --- | --- | --- |
| `livekit.url` | `""` | yes | non-empty string | LiveKit server URL |
| `livekit.token` | `""` | yes* | string | Startup token for the bridge participant. If non-empty, it wins over `LIVEKIT_TOKEN`. |
| `LIVEKIT_TOKEN` | unset | yes* | string | Fallback startup token from the `LIVEKIT_TOKEN` environment variable when `livekit.token` is empty |

\* One of `livekit.token` or `LIVEKIT_TOKEN` must be non-empty.

Notes:

- startup fails if `livekit.url` is empty
- startup fails if both token sources are empty
- `LIVEKIT_TOKEN` is an environment variable, not a ROS parameter

### Watchdog

| Parameter | Default | Allowed values | Notes |
| --- | --- | --- | --- |
| `health.watchdog.enabled` | `true` | `true`, `false` | Enables shutdown after the recovery timeout expires |
| `health.watchdog.recovery_timeout_seconds` | `75.0` | double `>= 0.0` | Maximum time the bridge may spend recovering connectivity before it exits |

Notes:

- when the recovery timeout expires, the bridge logs the failure, shuts down, and exits non-zero
- the default 75-second timeout keeps recovery bounded while the SDK owns reconnect

### Diagnostics

The bridge publishes its connection state on `/diagnostics` once per second and on every change.
The status is named `livekit_ros2_bridge: connection` and carries a `connection_state` key.

| State | Level |
| --- | --- |
| `Connected` | `OK` |
| `Reconnecting` | `WARN` |
| `Disconnected` | `ERROR` |

Each change also logs a `connection_state_changed` event with the new `state`.

### Blocking SDK calls

LiveKit SDK calls that can block run on bridge-owned worker threads, not on the ROS executor or on SDK callback threads: publishing and unpublishing data, video and audio tracks, capturing video and audio frames, sending `lkros.status` packets and `lkros.echo.once` byte streams, and subscribing to the audio output track. A slow or unreachable server delays only the call involved, and a call that never returns is left behind rather than waited for.

Some blocking work is not isolated this way:

- a `captureFrame`, publish or unpublish call that never returns wedges only that publisher's worker: it drops frames until the subscription is closed, and a client that keeps renewing the subscription keeps the wedged publisher alive
- a data-track unpublish that never returns keeps that topic from getting a new track while it is stuck, because the new track is created behind it on the same track name; each `lkros.status` for that topic is held for the full wait (see [Data-Track Delivery](protocol.md#data-track-delivery)) and then sent with an empty `delivery.track_name`
- a key frame request can wait inside a user-supplied GStreamer element, blocking the requesting thread until it returns, but stopping or destroying the pipeline does not wait for it
- setting a device-backed GStreamer source to `PLAYING` still runs on the executor while the subscription is created
- tearing down a device-backed GStreamer source with `set_state(NULL)` during pipeline stop or close can block the executor
- RPC method registration and unregistration (unregistration runs during shutdown), `stop()` and `connect()` on the connection, and the audio-output reader threads call the SDK directly
- `livekit::shutdown()` can run while abandoned calls are still inside the SDK

Limits, which are not configurable:

- Droppable calls are refused once 48 calls are running; a refused call is dropped, never run inline
- unpublish and teardown calls are Required and may use 16 more slots above that limit (64 total); an unpublish refused even then is not retried
- at most 8 `lkros.echo.once` byte-stream sends are outstanding at a time

Behavior to expect:

- unpublishing a data, video or audio track is asynchronous, and at shutdown it is best effort within about 1 s
- a client that subscribes again to the same video or audio stream right away may briefly see the new track overlap the previous track's unpublish under the same name; the server's behavior in that case is unverified
- if the SDK is slow, raw video keeps only the newest frame and drops the rest
- if encoded (`pre_encoded`) video queues up beyond 30 frames, the overflow is a discontinuity: the stream waits for the next key frame
- a video publish or capture failure restarts the pipeline one frame later
- a worker whose Droppable start is refused at the limit tries again as Required when a Required task is queued behind it, and a drain started as Required never runs a Droppable task: it hands the queue to a Droppable drain and, if that is refused, drops that one task
- `lkros.echo.once` returns `none` when 8 sends are already outstanding or the call limit above is reached
- shutdown can take up to about 1 s longer while calls finish; if calls are still stuck, the bridge logs `blocking_calls_abandoned` and keeps the connection alive for the rest of the process instead of freeing it

Related log events:

- `blocking_calls_outstanding`: 16 or more calls are running, or one has gone 5 s without progress; carries `alive` (calls running), `stuck` (calls with no progress for 5 s), `oldest_label` and `oldest_age_ms`, and `count`, the number of events folded by the 5 s throttle. The "oldest" call is the one touched least recently, and its age is the time since it started or last made progress (a worker is touched after each task), not its total run time
- `blocking_call_dropped`: a call or task was dropped and not run. `reason` is `cap` (at the limit) or `spawn_failed` (the thread could not start) when the runner refuses a call, and the runner also carries `alive`, `oldest_label` and `oldest_age_ms`. A worker logs it only when it drops a Required task, with `queue_overflow` (its queue overflowed), `drain_refused` (the runner refused to start its thread) or `closed` (it was closed with tasks queued). Every event is throttled to every 5 s with a folded `count`: Droppable and Required runner refusals have separate windows (so a refused unpublish is always logged under its own label), and each worker reason has its own window
- `blocking_call_failed`: a call or worker task threw an error nothing else handled; throttled to every 5 s with a folded `count`, in separate windows for Droppable and Required calls
- `blocking_calls_abandoned`: shutdown waited 1 s and left `abandoned` calls running; it is logged before the connection is stopped, so it appears even if stopping or the SDK shutdown hangs
- `status_send_dropped`: an `lkros.status` packet was not sent because the call limit was reached or the worker thread could not start (at most every 5 s, with a folded `count`); while a send to one client session is still running, only its newest pending packet is kept
- `remote_track_subscribe_failed`: subscribing to a remote track failed, with a `reason` of `outside_room_event` or `publication_unavailable` when it could not be started, or `subscribe_call_failed` when the SDK call failed. A track whose subscribe call is still pending is reported as not subscribed, and asking again does not queue a second call
- `audio_stream_frames_dropped`: audio frames were dropped, because more than 100 ms of audio was waiting for the SDK, because the call limit refused them, or because `close()` discarded frames still queued; logged at info until the first audio publish succeeded and at warn after, at most every 5 s with a folded `count`
- `data_track_publish_failed`: creating a data track, or subscribing to its ROS topic, failed. A failed create is logged once, unthrottled, with a `reason` or the SDK `error` (for example `local_participant_unavailable`), as is a failed ROS topic subscription; any other create error is logged with the topic and track name, throttled to every 5 s with a folded `count`
- `data_track_unpublish_dropped`: a required data-track unpublish could not be queued because the runner refused to start its worker; carries `resource`, `track_name`, `reason` (`refused`), and `count`, folded at most every 5 s

### Service calls

| Parameter | Default | Allowed values | Notes |
| --- | --- | --- | --- |
| `rpc.service_call.default_timeout_seconds` | `2.0` | double `> 0.0` | Deadline of a `ros2.service.call` request without a positive `timeout_ms` |

Notes:

- a request's own positive `timeout_ms` always wins
- raise it when a service takes longer to answer than clients wait for, such as one that starts a recording by
  subscribing to every topic: the call fails with a timeout and the late response is dropped

### Access rules

| Parameter | Default | Allowed values | Notes |
| --- | --- | --- | --- |
| `access.rules.publish.allow` | `[]` | array of ROS resource patterns | Allowlist for `ros2.topic.pub`. Empty allowlist allows nothing. |
| `access.rules.publish.deny` | `[]` | array of ROS resource patterns | Denylist for `ros2.topic.pub` |
| `access.rules.subscribe.allow` | `[]` | array of ROS resource patterns | Allowlist for topic subscriptions and `ros2.topic.list`. Empty allowlist allows nothing. |
| `access.rules.subscribe.deny` | `[]` | array of ROS resource patterns | Denylist for topic subscriptions and `ros2.topic.list` |
| `access.rules.service.allow` | `[]` | array of ROS resource patterns | Allowlist for `ros2.service.call` and `ros2.service.list`. Empty allowlist allows nothing. |
| `access.rules.service.deny` | `[]` | array of ROS resource patterns | Denylist for `ros2.service.call` and `ros2.service.list` |

Behavior notes:

- deny rules win over allow rules
- rules are global and name-based, not requester-specific
- other video targets do not use `access.rules.subscribe.*`; they are controlled by `video_other_ids` and `video.other.*`
- a forbidden topic subscription is reported as `forbidden` in `lkros.status`

Pattern notes:

- `*` matches the entire operation
- `/foo/bar` matches exactly `/foo/bar`
- `/foo/*` matches descendants under `/foo` but not `/foo` itself
- names are normalized before matching: surrounding whitespace is trimmed, repeated `/` collapses, a missing leading `/` is added, and trailing `/` is removed except for `/`
- empty strings in the arrays are ignored

### Video

#### Defaults

| Parameter | Default | Allowed values | Notes |
| --- | --- | --- | --- |
| `video.publish.codec` | `auto` | `auto`, `vp8`, `h264`, `av1`, `vp9`, `h265` | Global LiveKit codec setting |
| `video.publish.max_bitrate_bps` | `0` | integer `>= 0` | Global LiveKit max bitrate in bps |
| `video.publish.max_framerate` | `0.0` | double `>= 0.0` | Global LiveKit max framerate |
| `video.publish.simulcast` | `auto` | `auto`, `enabled`, `disabled` | Global LiveKit simulcast setting |

Publish default notes:

- these defaults expose the same publish controls described in LiveKit's [video track configuration guide](https://docs.livekit.io/transport/media/advanced/) and C++ [`TrackPublishOptions` reference](https://docs.livekit.io/reference/client-sdk-cpp/structlivekit_1_1TrackPublishOptions.html); the bridge forwards them directly when it publishes a video track
- these defaults apply to ROS video topics, other video sources, and the built-in ROS fallback rule, except sources with `publish.encoder: pre_encoded`
- `auto` or `0` means "use LiveKit SDK default behavior" for that field
- entry-level overrides merge per field with these global defaults (not for `pre_encoded` sources)

#### ROS topics

These entries apply to ROS topics, not other video sources.

| Parameter | Default | Allowed values | Notes |
| --- | --- | --- | --- |
| `video_topic_ids` | `[]` | array of ids | ROS video topic ids defined under `video.topics.<id>.*` |
| `video.topics.<id>.pattern` | none | ROS topic pattern | Required topic pattern for this entry |
| `video.topics.<id>.transform` | `""` | GStreamer middle fragment | Optional processing stages inserted after bridge-managed ROS ingress |
| `video.topics.<id>.publish.codec` | `""` | `""`, `auto`, `vp8`, `h264`, `av1`, `vp9`, `h265` | Empty inherits `video.publish.codec` |
| `video.topics.<id>.publish.max_bitrate_bps` | `-1` | integer `>= -1` | `-1` inherits `video.publish.max_bitrate_bps` |
| `video.topics.<id>.publish.max_framerate` | `-1.0` | double `>= -1.0` | `-1.0` inherits `video.publish.max_framerate` |
| `video.topics.<id>.publish.simulcast` | `""` | `""`, `auto`, `enabled`, `disabled` | Empty inherits `video.publish.simulcast` |

Topic notes:

- duplicate ids in `video_topic_ids` are rejected at startup
- every entry under `video.topics.<id>.*` must have a matching id in `video_topic_ids`
- `video_topic_ids` stays at the root because `generate_parameter_library` 0.6 cannot nest it in the supported distro matrix
- all matching entries are considered
- the longest matching pattern wins
- same-length ties keep declaration order
- if no user entry matches, the built-in `default_ros` entry matches `/*` with no extra `transform`
- explicit entry values of `auto` or `0` still count as overrides and reset that field back to LiveKit SDK default behavior

Pipeline notes:

- ROS raw image topic: `appsrc(caps from Image) ! <transform> ! <bridge tail>`
- ROS compressed image topic: `appsrc(image/jpeg|image/png) ! jpegdec|pngdec ! <transform> ! <bridge tail>`
- the bridge tail is always `queue max-size-buffers=2 leaky=downstream ! videoconvert ! video/x-raw,format=I420 ! appsink`
- `transform` should contain only optional middle-of-pipeline stages
- `transform` must not define `appsrc` or `appsink`; the bridge owns those endpoints
- `transform` is validated with GStreamer at startup
- the bridge does not interpolate placeholders such as `{topic}` inside `transform`

Supported ROS video inputs:

- ROS topics must resolve to `sensor_msgs/msg/Image` or `sensor_msgs/msg/CompressedImage`
- for `sensor_msgs/msg/Image`, supported encodings are `mono8`, `mono16`, `rgb8`, `bgr8`, `rgba8`, `bgra8`, `yuv422`, and `yuv422_yuy2`
- for `sensor_msgs/msg/CompressedImage`, supported payloads are JPEG and PNG, including image_transport-style format strings that name `jpeg`, `jpg`, or `png`

#### Other video sources

| Parameter | Default | Allowed values | Notes |
| --- | --- | --- | --- |
| `video_other_ids` | `[]` | array of ids | Other video ids defined under `video.other.<id>.*` |
| `video.other.<id>.source` | none | non-empty GStreamer ingress fragment | Required ingress fragment such as `uridecodebin`, `v4l2src`, or `videotestsrc` |
| `video.other.<id>.transform` | `""` | GStreamer middle fragment | Optional processing stages inserted after the ingress |
| `video.other.<id>.publish.encoder` | `""` | `""`, `auto`, `pre_encoded` | `pre_encoded` forwards the source's encoded video to LiveKit without decoding or re-encoding it; see [Cameras that already encode video](#cameras-that-already-encode-video). Empty or `auto` lets LiveKit encode. Conflicting settings fail startup. |
| `video.other.<id>.publish.codec` | `""` | `""`, `auto`, `vp8`, `h264`, `av1`, `vp9`, `h265` | Empty inherits `video.publish.codec`. With `publish.encoder: pre_encoded`, only empty or `auto` is accepted; the camera's codec is used |
| `video.other.<id>.publish.max_bitrate_bps` | `-1` | integer `>= -1` | `-1` inherits `video.publish.max_bitrate_bps` |
| `video.other.<id>.publish.max_framerate` | `-1.0` | double `>= -1.0` | `-1.0` inherits `video.publish.max_framerate` |
| `video.other.<id>.publish.simulcast` | `""` | `""`, `auto`, `enabled`, `disabled` | Empty inherits `video.publish.simulcast` |

Other video notes:

- duplicate ids in `video_other_ids` are rejected at startup
- every entry under `video.other.<id>.*` must have a matching id in `video_other_ids`
- `video_other_ids` stays at the root because `generate_parameter_library` 0.6 cannot nest it in the supported distro matrix
- `source` is required and must be non-empty after trimming
- `source` should start with a concrete ingress element such as `uridecodebin`, `v4l2src`, or `videotestsrc` (not `uridecodebin` with `pre_encoded`)
- `transform` is optional and sits between your ingress and the bridge-owned tail; `pre_encoded` requires it empty
- the bridge always appends `queue max-size-buffers=2 leaky=downstream ! videoconvert ! video/x-raw,format=I420 ! appsink`, except with `pre_encoded`, which has its own tail (see [Cameras that already encode video](#cameras-that-already-encode-video))
- neither `source` nor `transform` may define `appsrc` or `appsink`; the bridge owns those endpoints
- startup validates `source` plus `transform` with GStreamer, but runtime failures can still happen when a stream actually starts
- explicit entry values of `auto` or `0` still count as overrides and reset that field back to LiveKit SDK default behavior

Lookup notes:

- clients request these sources with `kind: "other_video"` and the source id as `name`
- lookup trims only surrounding whitespace from the requested name
- other video track names percent-encode bytes outside RFC 3986 unreserved characters
- other video sources are not gated by `access.rules.subscribe.*`; availability is controlled by which ids exist in `video_other_ids` and `video.other.*`
- configured ids are advertised in configured order as `video.other.ids` through the [`lkros.capability`](protocol.md#rpc-lkroscapability) RPC, so clients can discover which sources exist

### Audio

#### Audio defaults

| Parameter | Default | Allowed values | Notes |
| --- | --- | --- | --- |
| `audio.publish.max_bitrate_bps` | `0` | int `>= 0` | Global LiveKit max audio bitrate override in bps. `0` uses SDK defaults. |
| `audio.publish.dtx` | `auto` | `auto`, `enabled`, `disabled` | Global LiveKit DTX override. |
| `audio.publish.red` | `auto` | `auto`, `enabled`, `disabled` | Global LiveKit RED override. |

Notes:

- `auto` leaves the LiveKit SDK default (off) in place
- per-source `publish.*` values override these globals; `-1` (bitrate) or `""` (dtx/red) inherit the global
- if the SDK is slow to take audio, the bridge keeps at most 100 ms of queued audio, dropping the oldest frames, and logs `audio_stream_frames_dropped` (see [Blocking SDK calls](#blocking-sdk-calls))

#### Other audio sources

| Parameter | Default | Allowed values | Notes |
| --- | --- | --- | --- |
| `audio_other_ids` | `[]` | array of ids | Other audio ids to load from `audio.other.<id>.*` |
| `audio.other.<id>.source` | — | GStreamer fragment | Required. Ingress fragment for this other audio source (e.g. `audiotestsrc`, `pulsesrc`). |
| `audio.other.<id>.transform` | `""` | GStreamer fragment | Optional transform fragment inserted after other audio ingress |
| `audio.other.<id>.publish.max_bitrate_bps` | `-1` | int `>= -1` | Optional LiveKit max audio bitrate override in bps. `-1` inherits from `audio.publish.max_bitrate_bps`. |
| `audio.other.<id>.publish.dtx` | `""` | `""`, `auto`, `enabled`, `disabled` | Optional LiveKit DTX override. Empty inherits from `audio.publish.dtx`. |
| `audio.other.<id>.publish.red` | `""` | `""`, `auto`, `enabled`, `disabled` | Optional LiveKit RED override. Empty inherits from `audio.publish.red`. |

Notes:

- duplicate ids in `audio_other_ids` are rejected at startup
- every entry under `audio.other.<id>.*` must have a matching id in `audio_other_ids`
- `audio_other_ids` stays at the root because `generate_parameter_library` 0.6 cannot nest it in the supported distro matrix
- `source` is required and must be non-empty after trimming
- `source` should start with a concrete ingress element such as `audiotestsrc` or `pulsesrc`
- `transform` is optional and sits between your ingress and the bridge-owned tail
- the bridge always appends `queue max-size-time=100ms leaky=downstream ! audioconvert ! audioresample ! audio/x-raw,format=S16LE,channels=1,rate=48000 ! appsink`
- neither `source` nor `transform` may define `appsrc` or `appsink`; the bridge owns those endpoints
- startup validates `source` plus `transform` with GStreamer, but runtime failures can still happen when a stream actually starts
- every configured source publishes as exactly one mono audio track; stereo is client-side routing of two mono tracks

Lookup notes:

- clients request these sources with `kind: "other_audio"` and the source id as `name`
- lookup trims only surrounding whitespace from the requested name
- other audio track names percent-encode bytes outside RFC 3986 unreserved characters
- other audio sources are not gated by `access.rules.subscribe.*`; availability is controlled by which ids exist in `audio_other_ids` and `audio.other.*`
- configured ids are advertised in configured order as `audio.other.ids` through the [`lkros.capability`](protocol.md#rpc-lkroscapability) RPC, so clients can discover which sources exist

#### Audio output

| Parameter | Default | Allowed values | Notes |
| --- | --- | --- | --- |
| `audio.out.sink` | `""` | non-empty GStreamer sink fragment | Audio output playback pipeline. Empty (default) disables audio output entirely. |

Behavior notes:

- audio output is disabled by default
- a non-empty `audio.out.sink` enables the feature and advertises `audio.out`, with the `track_name` to publish, through the [`lkros.capability`](protocol.md#rpc-lkroscapability) RPC, so clients can tell whether a bridge plays audio output
- the bridge connects with auto-subscribe disabled and subscribes only to the fixed-name audio output track (`lkros.audio.out`); other published media is never received
- the bridge performs no identity checks on the audio output publisher; who may publish is enforced by the application layer
- subscribing to the output track is a blocking SDK request that runs on a worker thread; `audio_out_subscribe_failed` is logged only when the subscribe could not be started (no such track, or the call limit refused it), and a failure inside the SDK call is logged as `remote_track_subscribe_failed`
- the playback pipeline is `appsrc ! audioconvert ! audioresample ! <audio.out.sink>`; appsrc is the only bridge-owned buffer and holds at most 200 ms, dropping the oldest audio beyond that, so an output that falls behind skips instead of building up delay; the fragment is inserted verbatim after those bridge-owned stages
- `audio.out.sink` must not define `appsrc` or `appsink`; the bridge owns those endpoints
- playback is paced by arrival: the bridge sets `sync=false` on every sink in the fragment, overriding the fragment's own setting, so outputs that buffer more than they declare (e.g. `alsasink` through the ALSA pulse plugin) still play
- output-device failures restart the pipeline at a bounded rate (~4/s) and only while audio is arriving; a missing device never crashes the node, never cycles while idle, and self-heals when audio arrives with the device restored
- mute needs no bridge reaction; the sink stays claimed until the track is unpublished

Fragment notes:

- raw ALSA: `alsasink device=...`
- a sound server (e.g. `pulsesink server=...`): needs access to the sound server's socket
- a networked audio device: any GStreamer sink fragment that terminates in an audio device

### QoS

| Parameter | Default | Allowed values | Notes |
| --- | --- | --- | --- |
| `subscription_qos_ids` | `[]` | array of ids | QoS ids to load from `subscription.qos.<id>.*` |
| `subscription.qos.<id>.pattern` | `""` | ROS topic pattern | Required for each referenced id |
| `subscription.qos.<id>.reliability` | `auto` | `auto`, `reliable`, `best_effort` | Reliability override for matching topics |
| `subscription.qos.<id>.durability` | `auto` | `auto`, `volatile`, `transient_local` | Durability override for matching topics |

Resolution notes:

- overrides apply only to ROS topic subscriptions
- they affect both data-track subscriptions and ROS video topic subscriptions
- if multiple overrides match, the longest matching pattern wins
- same-length ties keep declaration order
- each QoS axis resolves independently: explicit override, then visible publisher QoS, then the subscription-class base QoS
- without a matching override, the bridge only infers `reliability` and `durability` from visible publishers
- if publishers disagree, the bridge chooses the weaker compatible policy for that axis
- publisher `unknown` and `system_default` policies do not contribute to inference
- data-track subscriptions start from `KeepLast(2)`
- ROS video topic subscriptions start from `KeepLast(1)`
- QoS is resolved only when the shared subscription is created or recreated later; it is not live-reconciled after that

## Common scenarios

### RTSP or device inputs

Use `video.other.*` when the bridge should ingest video directly from GStreamer instead of subscribing to an existing ROS `sensor_msgs/msg/Image` or `sensor_msgs/msg/CompressedImage` topic.

1. Define one or more other video ids and give each one a `source` fragment.

   ```yaml
   livekit_ros2_bridge:
     ros__parameters:
       video_other_ids: ["front_rtsp", "usb_cam"]

       video.other.front_rtsp.source: "uridecodebin uri=rtsp://127.0.0.1:8554/front source::latency=0"
       video.other.front_rtsp.transform: "videoscale ! video/x-raw,width=1280,height=720"
       video.other.front_rtsp.publish.codec: "h264"

       video.other.usb_cam.source: "v4l2src device=/dev/video0 do-timestamp=true"
       video.other.usb_cam.transform: ""
       video.other.usb_cam.publish.max_framerate: 30.0
   ```

2. Keep the pipeline boundaries in the right place.

   - `source` should start with the ingress stage such as `uridecodebin` or `v4l2src`
   - `transform` is optional and should contain only middle-of-pipeline processing stages
   - do not put `appsrc` or `appsink` into either fragment; the bridge owns those endpoints and appends its own tail (queue, convert to I420, appsink; `pre_encoded` differs, see [Cameras that already encode video](#cameras-that-already-encode-video))
   - leave `video.publish.*` and per-source `publish.*` unset unless you need to force codec, bitrate, framerate, or simulcast behavior
   - other video sources do not need `access.rules.subscribe.allow`; they become available because they are declared in `video_other_ids`

3. Request the source by id from the client with `kind: "other_video"`.

   ```json
   {
     "v": 2,
     "type": "lkros.heartbeat",
     "subscriptions": [
       {
         "kind": "other_video",
         "name": "front_rtsp"
       },
       {
         "kind": "other_video",
         "name": "usb_cam"
       }
     ]
   }
   ```

4. Expect video delivery in `lkros.status`.

   - the `name` is the trimmed source id
   - an active entry reports `delivery.kind: "video"`
   - the track name is deterministic, for example `lkros.video.other.front_rtsp`
   - if the source id contains reserved bytes, the track-name suffix is percent-encoded
   - if a client asks for a source that does not exist, the bridge reports `not_found`

### Cameras that already encode video

By default the bridge decodes a camera's video and LiveKit encodes it again. Set `publish.encoder: pre_encoded` on the source and the bridge forwards the camera's H.264, H.265, or AV1 to LiveKit unchanged, which saves CPU and delay. Viewers get no fallback codec, so use H.264 unless every viewer can decode the camera's codec; H.265 and AV1 are experimental, and H.265 needs LiveKit server 1.13.11 or later.

```yaml
livekit_ros2_bridge:
  ros__parameters:
    video_other_ids: ["front_cam"]

    video.other.front_cam.source: "rtspsrc location=rtsp://<camera-ip>/<stream-path> protocols=tcp latency=200 ! rtph264depay request-keyframe=true ! h264parse config-interval=-1"
    video.other.front_cam.publish.encoder: "pre_encoded"
    video.other.front_cam.publish.max_bitrate_bps: 2000000  # the camera's configured bitrate
```

- end `source` with the camera codec's parser: `h264parse config-interval=-1`, `h265parse config-interval=-1`, or `av1parse` (from `gstreamer1.0-plugins-bad`, which the runtime environment must provide); don't use `uridecodebin`, which decodes the stream
- the track keeps the codec of the first keyframe; frames in another codec are dropped and logged as `video_stream_passthrough_codec_changed`, so restart the bridge to publish the new codec
- bitrate, resolution, and frame rate come from the camera; set `publish.max_bitrate_bps` to the camera's configured bitrate, and leave `transform` and the other `publish.*` keys unset, since global `video.publish.*` defaults don't apply
- configure the camera with a keyframe interval of about 1 s and no B-frames (H.264: Baseline or Main profile); a stream that only recovers with intra refresh never publishes, since keyframes must be IDR (H.265: IDR, CRA, or BLA) pictures
- LiveKit's keyframe requests (a viewer joins, or recovers from packet loss) are forwarded to the source and repeated every 500 ms until a keyframe is sent; the bridge logs `video_stream_passthrough_viewer_key_frame_request` (at most every 5 s), and `video_stream_passthrough_feedback_failed` if reading LiveKit's requests fails
- if `publish.max_bitrate_bps` is set and the bridge sends more than 1.5x LiveKit's target over a 3 s window, it logs `video_stream_passthrough_over_budget` (at most once per window); lower the camera's bitrate or check the network, since LiveKit also lowers its target on a congested link
- if LiveKit refuses or rejects a frame, the bridge logs `video_stream_passthrough_send_failed` (at most every 5 s) and skips frames until the next keyframe
- if publishing the track fails, or a send throws an error other than a rejected frame, the bridge logs `video_stream_capture_failed` and restarts the pipeline, at the next frame rather than at once
- if a published track is still waiting for a keyframe 5 s after the first frame it discarded or refused, the bridge logs `video_stream_passthrough_key_frame_stalled` and restarts the pipeline
- the wait doubles after each restart that gets no keyframe, up to 30 s, and resets when a keyframe is sent

### Cab microphones

Use `audio.other.*` when the bridge should ingest audio directly from GStreamer instead of subscribing to a ROS audio topic. Each configured source becomes one mono audio track; route two tracks to left/right speakers for a stereo-operator experience.

1. Define one or more other audio ids and give each one a `source` fragment.

   ```yaml
   livekit_ros2_bridge:
     ros__parameters:
       audio_other_ids: ["left_mic", "right_mic"]

       audio.other.left_mic.source: "pulsesrc device=alsa_input.pci-0000_00_1f.3.analog-stereo"
       audio.other.left_mic.transform: "volume volume=0.8"
       audio.other.left_mic.publish.max_bitrate_bps: 64000

       audio.other.right_mic.source: "pulsesrc device=alsa_input.pci-0000_00_1f.3.analog-stereo"
       audio.other.right_mic.publish.dtx: "enabled"
   ```

2. Keep the pipeline boundaries in the right place.

   - `source` should start with the ingress stage such as `audiotestsrc` or `pulsesrc`
   - `transform` is optional and should contain only middle-of-pipeline processing stages
   - do not put `appsrc` or `appsink` into either fragment; the bridge owns those endpoints and appends its own queue/convert/resample/mono-48k/appsink tail
   - leave `audio.publish.*` and per-source `publish.*` unset unless you need to force bitrate, DTX, or RED behavior
   - other audio sources do not need `access.rules.subscribe.allow`; they become available because they are declared in `audio_other_ids`

3. Request the source by id from the client with `kind: "other_audio"`.

   ```json
   {
     "v": 2,
     "type": "lkros.heartbeat",
     "subscriptions": [
       {
         "kind": "other_audio",
         "name": "left_mic"
       },
       {
         "kind": "other_audio",
         "name": "right_mic"
       }
     ]
   }
   ```

4. Expect audio delivery in `lkros.status`.

   - the `name` is the trimmed source id
   - an active entry reports `delivery.kind: "audio"`
   - the track name is deterministic, for example `lkros.audio.other.left_mic`
   - if the source id contains reserved bytes, the track-name suffix is percent-encoded
   - if a client asks for a source that does not exist, the bridge reports `not_found`

### Audio output playback

Set `audio.out.sink` when the bridge should play client-published audio through an output device on the bridge host. The feature is off unless the fragment is configured.

1. Configure the output device as one free-form GStreamer sink fragment.

   ```yaml
   livekit_ros2_bridge:
     ros__parameters:
       audio.out.sink: "alsasink device=hw:0,0"
   ```

   - the fragment is deployment's choice: raw ALSA, a sound server, or a networked audio device — bridge code is identical either way
   - the sink's GStreamer plugin is deployment's to install: `alsasink` needs the ALSA plugin (`gstreamer1.0-alsa` on Debian/Ubuntu) in the runtime image; without it, startup fails with `no element "alsasink"`
   - do not put `appsrc` or `appsink` into the fragment; the bridge owns those endpoints and prepends its own appsrc/convert/resample stages
   - if the bridge runs in a container, give it access to the audio device (e.g. `/dev/snd`)

2. Expect the feature to be discoverable.

   - `lkros.capability` answers `{"v": 2, "features": {"audio": {"out": {"track_name": "lkros.audio.out"}}}}`
   - with `audio.out.sink` empty (or absent), `features` has no `audio.out` key and no track is ever subscribed

3. Expect one output track at a time.

   - the first `lkros.audio.out` track to deliver audio claims the sink; unpublishing it or disconnecting releases the sink, and the bridge binds to the next output track's first frame
   - a second live output track is logged and dropped; it never steals the sink
   - the bridge performs no identity checks on the publisher; who may publish is up to the application

4. Expect bounded, self-healing playback.

   - a missing output device restarts the pipeline at ~4/s only while audio arrives, and never crashes the node
   - plugging the output device in mid-stream restores audio output without a node restart
