# Logging

This document describes the log lines `livekit_ros2_bridge` writes: their format, the loggers they
come from, what each level means, and every event the bridge can emit. It is written for people who
read the logs, search them, or build alerts on them.

## Contents

- [Line format](#line-format)
- [Loggers](#loggers)
- [Levels](#levels)
- [Events](#events)
- [Rate limiting](#rate-limiting)
- [Stability](#stability)
- [Diagnostics](#diagnostics)

## Line format

The bridge logs through the ROS logging system, which adds its own prefix. With the default console
format a line looks like this:

```text
[WARN] [1767312000.123456789] [livekit_ros2_bridge.rpc_router]: event=rpc_request_rejected method=ros2.service.call request_id=7f3c2a requester_identity=operator-1 reason=forbidden service=/restricted/srv
```

After the ROS prefix, the message starts with `event=<name>` and is followed by space-separated
`key=value` fields. Event names and field keys are `snake_case`. The prefix itself depends on your
ROS logging configuration, for example `RCUTILS_CONSOLE_OUTPUT_FORMAT`.

- Each event is one log call, so it is one line. Quoted values escape newlines.
- The field order of an event is stable in practice, but parsers should look fields up by key
  rather than by position.
- Numbers are written as is, booleans as `true` and `false`, and enum values by name, such as
  `state=Reconnecting`.

### Quoting

Free text from exceptions and libraries, and strings that a client can send, are quoted and
escaped, so they cannot break `key=value` parsing or add lines to the log. They appear as `key="…"`
in the [events table](#events):

- `error` on every event that has it. It holds the text of an exception, SDK error or library error.
  If the exception is not a `std::exception`, the value is the plain word `unknown_exception`
  instead, without quotes.
- `reason` on `audio_out_sink_restart_scheduled`, `audio_stream_pipeline_recovery_scheduled`,
  `video_stream_pipeline_recovery_scheduled` and `video_stream_pipeline_recovery_disabled`, where
  it carries the text of a pipeline failure. Every other `reason` is a fixed word and is bare.
- `track_name` on `audio_out_reader_started`, `audio_out_track_ignored`, `remote_track_published`
  and `remote_track_unpublished`
- `kind` and `name` on `unsupported_heartbeat_kind`
- `hint` and `offered_caps`
- `topic` on `livekit_packet_dropped`, `topic_publish_request_rejected` and
  `topic_publish_request_failed`
- `interface_type` on `topic_publish_request_rejected`, `service_call_failed` and
  `service_call_rejected`
- `service` on `rpc_request_failed`, `rpc_request_rejected`, `service_call_failed` and
  `service_call_rejected`
- `resource` on `rpc_request_rejected`
- `session_id` on `heartbeat_dropped`, `heartbeat_client_session_conflict` and
  `subscription_status_publish_failed`

Inside the quotes, `\`, `"`, newline, carriage return and tab become `\\`, `\"`, `\n`, `\r` and
`\t`. Every other control character below 0x20, and DEL (0x7f), becomes `\x` followed by exactly two
lowercase hexadecimal digits, such as `\x01` or `\x7f`. Bytes of non-ASCII UTF-8 text pass through
unchanged.

Every other value is bare: it is written as is, without quotes or escaping. That includes
identities and ids, such as `requester_identity`, `participant_identity`, `destination_identity`,
`existing_requester_identity`, `request_id`, `track_sid` and `stream_key`. A bare value can contain
spaces. The same key can be quoted on one event and bare on another. For example `topic` is bare on
`byte_stream_send_failed` and the video stream events, `resource` is bare on every event except
`rpc_request_rejected`, and `service` and `interface_type` are bare on `service_response_dropped`.
The events table shows which.

### Fallback values

A few fields have a stand-in for a missing value. A fallback is always written bare, without quotes:

- `<unknown>` is written when a value that is normally present is empty or unavailable, for
  example an empty `request_id`, `requester_identity` or `track_sid`. Some quoted fields use it
  too: an empty `error`, `reason`, `topic`, `interface_type`, `service` or `resource` is written as
  `<unknown>` on the events that provide the fallback, and as `""` (an empty quoted value) on the
  others.
- `<absent>` is written for `session_id`, and for the quoted `name` of `unsupported_heartbeat_kind`,
  when the client did not send one. A `session_id` or `name` that was sent but is empty is not
  absent: it is written as `""`.
- `<null>` is written for a null C string

## Loggers

Every line comes from a logger named `livekit_ros2_bridge.<component>`, except the lines logged
through the node's own logger, which is named after the node (`livekit_ros2_bridge` by default).
ROS lets you change the level of one logger at startup:

```bash
ros2 run livekit_ros2_bridge livekit_ros2_bridge_node --ros-args \
  --log-level livekit_ros2_bridge.rpc_router:=debug
```

ROS also resolves a logger's level through its dotted parents, so
`--log-level livekit_ros2_bridge:=warn` sets every component that has no level of its own.

| Logger | What it covers |
| --- | --- |
| `livekit_ros2_bridge` (the node logger) | Node startup and shutdown, connection state, the connection watchdog, data packets on unsupported topics, and `audio_out_enabled` |
| `livekit_ros2_bridge.room_connection` | The LiveKit room: connect, reconnect and disconnect, publishing and unpublishing tracks, RPC registration, byte streams |
| `livekit_ros2_bridge.rpc_router` | RPC requests that are refused or fail |
| `livekit_ros2_bridge.subscription_lease_manager` | Heartbeats, subscriptions and their leases, status packets, echo-once replies |
| `livekit_ros2_bridge.ros_topic_publisher` | Publish requests (`ros2.topic.pub`) |
| `livekit_ros2_bridge.ros_service_caller` | Service calls |
| `livekit_ros2_bridge.data_track_publisher` | ROS topics delivered on data tracks |
| `livekit_ros2_bridge.ros_video_stream` | ROS image topics delivered as video |
| `livekit_ros2_bridge.video_track_publisher` | Publishing video tracks, including passthrough of encoded video |
| `livekit_ros2_bridge.gstreamer_video_stream` | Pipelines for other video sources |
| `livekit_ros2_bridge.gstreamer_video_pipeline` | GStreamer callbacks of video pipelines |
| `livekit_ros2_bridge.video_stream_spec` | Resolving a video topic to a stream |
| `livekit_ros2_bridge.audio_track_publisher` | Publishing audio tracks |
| `livekit_ros2_bridge.gstreamer_audio_stream` | Pipelines for other audio sources |
| `livekit_ros2_bridge.gstreamer_audio_pipeline` | GStreamer callbacks of audio pipelines |
| `livekit_ros2_bridge.audio_stream_spec` | Declared, but currently emits no events |
| `livekit_ros2_bridge.audio_out` | Audio output: the client's output track and its readers |
| `livekit_ros2_bridge.audio_out_sink` | Audio output: the sink pipeline |
| `livekit_ros2_bridge.ros_executor_queue` | The queue that runs bridge work on the ROS executor |
| `livekit_ros2_bridge.runtime_config` | Loading the node's parameters |

Only the audio output loggers (`audio_out`, `audio_out_sink`) emit debug lines.

## Levels

These are the levels as the code uses them today.

| Level | Meaning in this bridge |
| --- | --- |
| `error` | An unexpected exception or a failure of something the bridge needs: startup, configuration or connection failures, RPC registration, the ROS executor queue, exceptions escaping GStreamer callbacks or audio readers, and a request that failed inside the bridge (`rpc_request_failed`, `service_call_failed`, `topic_publish_request_failed`). The connection watchdog logs `connection_watchdog_shutdown` at `error` just before the process exits. |
| `warn` | A request or packet the bridge refused (`rpc_request_rejected`, `service_call_rejected`, `topic_publish_request_rejected`, `livekit_packet_rejected`, `livekit_packet_dropped`, `heartbeat_dropped`, `unsupported_heartbeat_kind`, `video_stream_spec_rejected`), or a failure the bridge recovers from or carries on after, such as a pipeline restart, a dropped frame, a service call timeout, or an SDK reconnect. A few failures to set something up for a client are also `warn`, for example `subscription_create_failed` and the `*_track_publish_failed` events. |
| `info` | Lifecycle and state changes: startup, room connection, track publish and unpublish, subscription created and pruned, connection state changes. A few notices about degraded streaming are also `info`, such as `video_stream_passthrough_waiting_for_key_frame`. |
| `debug` | Two events only: `audio_out_track_ignored` and `audio_out_sink_frame_dropped`. |

Because refusals are logged at `warn`, a client that sends bad requests produces warnings without any
fault in the bridge. `error` lines indicate a problem on the bridge side.

Three events are logged at more than one level, depending on the case. The events table says which
case uses which level:

- `connection_watchdog_unhealthy`: `info` for the startup case, `warn` when the connection leaves
  `Connected`
- `remote_track_subscribe_failed`: `error` when called outside a room event, `warn` otherwise
- `service_calls_settled`: `warn` for timeouts, `info` for shutdown and requester disconnects

## Events

The table lists every event, sorted by name. In the Fields column:

- a key ending in `?` is conditional: it is present only in some cases, or only at some of the
  places that log the event
- `key="…"` marks a quoted value, as described under [Quoting](#quoting)
- on a rate-limited event, a `count?` field follows the rule in the Rate limit column; see
  [Rate limiting](#rate-limiting)
- fields are listed in the order the code writes them, but see [Line format](#line-format) about
  depending on order

The Rate limit column is explained under [Rate limiting](#rate-limiting). Where an event is logged
from several places with different fields or levels, the row shows the union and the last column
says which case is which.

| Event | Level | Logger | Fields | Rate limit | When it fires |
| --- | --- | --- | --- | --- | --- |
| `audio_out_enabled` | info | `(node)` |  |  | Startup, when `audio.out.sink` is configured and the audio output manager is created. |
| `audio_out_first_frame` | info | `audio_out` | `reader_id`, `track_sid`, `sample_rate`, `channels`, `samples_per_channel`, `sink_bound` |  | First audio frame read from an output track; `sink_bound` says whether this reader owns the sink yet. |
| `audio_out_read_failed` | error | `audio_out` | `reader_id`, `track_sid`, `error="…"` |  | Reading a frame from the remote output track threw; the reader stops. |
| `audio_out_reader_failed` | error | `audio_out` | `reader_id`, `track_sid`, `error="…"` |  | The reader thread for an output track ended on an unexpected exception. |
| `audio_out_reader_start_failed` | warn | `audio_out` | `track_sid`, `error="…"` |  | The reader thread for an output track could not be started. |
| `audio_out_reader_started` | info | `audio_out` | `reader_id`, `track_sid`, `track_name="…"`, `participant_identity` |  | A reader started for the client's audio output track. |
| `audio_out_reader_stopped` | info | `audio_out` | `reader_id`, `track_sid`, `frames_received` |  | A reader ended; `frames_received` is the total it read. |
| `audio_out_reader_stopping` | info | `audio_out` | `track_sid`, `reason` |  | A reader was asked to stop. `reason` is `track_unpublished`, `track_unsubscribed`, `subscription_failed`, or `participant_disconnected`. |
| `audio_out_sink_callback_failed` | error | `audio_out_sink` | `callback`, `error="…"` |  | A GStreamer callback of the audio output sink threw; the exception was contained. |
| `audio_out_sink_frame_dropped` | debug | `audio_out_sink` | `reader_id`, `owner_id` |  | Frames from a reader that does not own the sink are being dropped; logged when the dropped reader changes. |
| `audio_out_sink_push_failed` | warn | `audio_out_sink` | `reason`, `flow_return`? |  | Pushing audio to the sink pipeline failed. `reason` is `buffer_alloc_failed`, `buffer_map_failed`, or `push_return` (with `flow_return`). |
| `audio_out_sink_restart_failed` | warn | `audio_out_sink` | `error="…"`, `count`? | 5 s, `count` if above 1 | Restarting the sink pipeline threw. Restarts continue only while frames arrive. |
| `audio_out_sink_restart_scheduled` | warn | `audio_out_sink` | `reason="…"`, `restart_delay_ms` |  | The sink pipeline reported an error; a restart is scheduled after `restart_delay_ms`. |
| `audio_out_sink_start_failed` | warn | `audio_out_sink` | `error="…"` |  | Starting the sink pipeline threw when a reader bound the sink; the next frame retries the start. |
| `audio_out_sink_started` | info | `audio_out_sink` | `caps` |  | The sink pipeline reached PLAYING; `caps` is the negotiated audio format. |
| `audio_out_stream_create_failed` | warn | `audio_out` | `track_sid`, `error="…"` |  | The bridge could not create a stream reader for a subscribed output track. |
| `audio_out_subscribe_failed` | warn | `audio_out` | `participant_identity`, `track_sid` |  | The bridge could not subscribe to the client's output track (the cause is logged as `remote_track_subscribe_failed`). |
| `audio_out_subscription_failed` | warn | `audio_out` | `participant_identity`, `track_sid`, `error="…"` |  | LiveKit reported that subscribing to the output track failed. |
| `audio_out_track_ignored` | debug | `audio_out` | `reason`, `track_sid`, `track_name="…"` |  | A subscribed remote track was not the audio output track and is ignored. |
| `audio_pipeline_callback_failed` | error | `gstreamer_audio_pipeline` | `callback`, `error="…"` |  | A GStreamer callback of an audio stream pipeline threw; the exception was contained. |
| `audio_stream_capture_failed` | warn | `audio_track_publisher` | `stream_key`, `error="…"` |  | The audio pipeline reported a capture failure. |
| `audio_stream_capture_failed_drop` | warn | `audio_track_publisher` | `stream_key`, `track_name`, `error="…"` | 1 s, no count | Handing a frame to LiveKit failed (for example backpressure); the frame is dropped and the stream stays up. |
| `audio_stream_frame_captured` | info | `audio_track_publisher` | `stream_key`, `track_name`, `sample_rate`, `channels` |  | First frame delivered to the published audio track (once per published track). |
| `audio_stream_pipeline_recovery_scheduled` | warn | `gstreamer_audio_stream` | `stream_key`, `reason="…"`, `restart_delay_ms`, `count` | 5 s, `count` | An audio pipeline failed; a restart is scheduled after `restart_delay_ms`. `count` is the failures since the last line. |
| `audio_stream_publish_failed_retry` | warn | `audio_track_publisher` | `stream_key`, `track_name`, `error="…"` | 1 s, no count | Publishing the audio track failed on the first frame; the publish is retried after a backoff. |
| `audio_stream_restart_failed` | warn | `audio_track_publisher` | `stream_key`, `error="…"`, `count` | 5 s, `count` | Restarting an audio pipeline after a failure threw. |
| `audio_stream_sample_unpack_failed` | warn | `audio_track_publisher` | `stream_key`, `error="…"` |  | A sample from the audio pipeline could not be unpacked. |
| `audio_track_publish_failed` | warn | `room_connection` | `track_name`, `track_sample_rate`, `track_channels`, `error="…"` |  | Publishing an audio track to LiveKit failed; the exception is rethrown to the caller. |
| `audio_track_publish_stale` | warn | `room_connection` | `track_name`, `track_sid` |  | The room changed while an audio track was being published; the track is left untracked. |
| `audio_track_published` | info | `room_connection` | `track_sid`, `track_name` |  | An audio track was published to the room. |
| `audio_track_unpublish_failed` | warn | `room_connection` | `track_name`, `track_sid`, `error="…"` |  | Unpublishing an audio track threw. |
| `audio_track_unpublished` | info | `room_connection` | `track_name`, `track_sid` |  | An audio track was unpublished from the room. |
| `byte_stream_send_failed` | warn | `room_connection` | `topic`, `destination_identity`, `error="…"` |  | Sending a byte stream (echo-once reply) to a client failed after it started. |
| `byte_stream_send_skipped` | warn | `room_connection` | `topic`, `reason` |  | A byte stream was not sent because the local participant was unavailable. |
| `connection_state_changed` | info | `(node)` | `state` |  | The bridge's connection state changed; `state` is `Connected`, `Reconnecting`, or `Disconnected`. |
| `connection_watchdog_recovered` | info | `(node)` | `unhealthy_duration_seconds` |  | The connection returned to `Connected` after the watchdog had started an outage timer. |
| `connection_watchdog_shutdown` | error | `(node)` | `shutdown_reason`, `recovery_timeout_seconds` |  | The watchdog's recovery timeout expired; the process exits with a failure status shortly after this line. |
| `connection_watchdog_unhealthy` | info / warn | `(node)` | `reason`?, `recovery_timeout_seconds`, `connection_state`? |  | The watchdog started an outage timer. Logged at info with `reason=startup_connect_pending` when the node starts, and at warn with `connection_state` when the connection leaves `Connected`. |
| `data_track_publish_failed` | warn | `data_track_publisher`, `room_connection` | `resource`?, `interface_type`?, `track_name`, `error="…"`?, `reason`?, `sdk_error_code`? |  | A data track could not be set up. Fired from the ROS topic publisher (subscription failed; has `resource`, `interface_type`) and from the room connection (publish failed; `reason` is `local_participant_unavailable` or `null_track`, or `sdk_error_code` and `error` carry the SDK failure). |
| `data_track_published` | info | `room_connection` | `track_name`, `track_sid` |  | A data track was published to the room. |
| `data_track_push_failed` | warn | `data_track_publisher` | `resource`, `track_name`, `sdk_error_code`, `error="…"`, `count`? | 5 s, `count` if above 1 | Pushing a message onto a data track failed. Rate limited per topic. |
| `data_track_unpublish_failed` | warn | `room_connection` | `track_name`, `track_sid`, `error="…"` |  | Unpublishing a data track threw. |
| `data_track_unpublished` | info | `room_connection` | `track_name`, `track_sid` |  | A data track was unpublished from the room. |
| `echo_once_send_failed` | warn | `subscription_lease_manager` | `resource`, `requester_identity`, `error="…"`, `count`? | 5 s, `count` if above 1 | Dispatching an echo-once reply failed synchronously; the client is told to retry. |
| `executor_pending_tasks_canceled` | warn | `ros_executor_queue` | `count` |  | The ROS executor queue shut down with queued work; `count` is the number of tasks canceled. |
| `executor_task_failed` | error | `ros_executor_queue` | `error="…"` |  | A queued ROS task threw. |
| `executor_task_rejected` | warn | `ros_executor_queue` | `reason`, `count`? | 5 s, `count` if above 1 | Work was submitted to the ROS executor queue after shutdown and rejected (`reason=shutdown`). |
| `executor_wake_failed` | error | `ros_executor_queue` | `error="…"` |  | Waking the ROS executor queue threw; the queue shuts down. |
| `heartbeat_client_session_conflict` | warn | `subscription_lease_manager` | `requester_identity`, `session_id="…"`, `existing_requester_identity`, `count` | 5 s, `count` | A heartbeat reused a `session_id` that is already leased to a different requester; the heartbeat is ignored. |
| `heartbeat_dropped` | warn | `subscription_lease_manager` | `reason`, `session_id="…"`, `count`? | 5 s, `count` if above 1 | A heartbeat without a requester identity could not be tied to a live client session and was dropped. |
| `livekit_initialize_failed` | error | `room_connection` |  |  | Initializing the LiveKit SDK failed; the bridge does not connect. |
| `livekit_packet_dropped` | warn | `(node)` | `reason`, `topic="…"`, `requester_identity`, `count`? | 5 s, `count` if above 1 | A data packet arrived on an unsupported topic (`reason=unsupported_topic`). |
| `livekit_packet_rejected` | warn | `ros_topic_publisher`, `subscription_lease_manager` | `reason`, `count`?, `requester_identity`?, `request_field`?, `error="…"`? | 5 s, `count` if above 1 | A data packet was rejected. `reason` is `missing_requester_identity` or `invalid_publish_request` (publish topic) or `invalid_heartbeat` (heartbeat topic). |
| `node_config_load_failed` | error | `runtime_config` | `stage`, `error="…"` |  | Loading the node's parameters failed at `stage`; the exception is rethrown and the node does not start. |
| `node_shutdown_start` | info | `(node)` |  |  | The runtime began shutting down. |
| `node_startup` | info | `(node)` | `version`, `protocol_version` |  | The node was constructed; carries the package and protocol versions. |
| `node_startup_failed` | error | `(node)` | `error="…"` |  | Creating the runtime threw; the exception is rethrown and the node does not start. |
| `remote_track_published` | info | `audio_out` | `participant_identity`, `track_sid`, `track_name="…"` |  | A remote participant published the audio output track. |
| `remote_track_snapshot_failed` | error | `room_connection` | `reason` |  | The bridge asked for the remote track snapshot outside a room event (`reason=outside_room_event`). |
| `remote_track_subscribe_failed` | warn / error | `room_connection` | `reason`?, `participant_identity`, `track_sid`, `error="…"`? |  | Subscribing to a remote track failed. `reason=outside_room_event` is logged at error; `reason=publication_unavailable` and an SDK `error` are logged at warn. |
| `remote_track_unpublished` | info | `audio_out` | `participant_identity`, `track_sid`, `track_name="…"` |  | A remote participant unpublished the audio output track. |
| `room_connect_failed` | error | `room_connection` | `reason`, `url`, `token_present`, `error="…"`? |  | Connecting to the room failed. `reason` is `connect_returned_false`, `exception` (with `error`), or `local_participant_unavailable`. |
| `room_connected` | info | `room_connection` | `url`, `room_sid`, `room_name` |  | The bridge connected to the room and activated it. |
| `room_disconnected` | warn | `room_connection` | `disconnect_reason` |  | LiveKit reported a disconnect; `disconnect_reason` is the SDK's reason name. |
| `room_eos` | warn | `room_connection` |  |  | LiveKit reported end of stream for the room; the bridge treats the room as disconnected. |
| `room_moved` | info | `room_connection` | `room_sid` |  | The room was moved to another server. |
| `room_reconnected` | info | `room_connection` | `room_sid` |  | The SDK finished reconnecting to the room. |
| `room_reconnecting` | warn | `room_connection` | `room_sid` |  | The SDK started reconnecting to the room. |
| `room_sid_changed` | info | `room_connection` | `room_sid` |  | The room's SID changed while connected. |
| `rpc_method_registration_failed` | error | `room_connection` | `method`, `error="…"` |  | Registering an RPC method with LiveKit threw. |
| `rpc_method_unregistration_failed` | error | `room_connection` | `method`, `error="…"` |  | Unregistering an RPC method threw. |
| `rpc_request_failed` | error | `room_connection`, `rpc_router` | `method`, `request_id`, `requester_identity`, `error="…"`, `service="…"`? |  | An RPC handler failed with an exception that is not a request validation error; the client receives an internal error. |
| `rpc_request_rejected` | warn | `rpc_router` | `method`, `request_id`, `requester_identity`, `reason`, `service="…"`?, `resource="…"`?, `request_field`?, `error="…"`? |  | An RPC request was refused. `reason` is `unauthorized` (no caller identity), `forbidden` (access policy; `service` or `resource` is set), or `invalid_request` (validation; `request_field` names the offending field when known). |
| `service_call_failed` | error | `ros_service_caller` | `reason`, `service="…"`, `interface_type="…"`, `requester_identity`, `error="…"` |  | Starting a service call failed after it was accepted (`reason=start_failed`). |
| `service_call_rejected` | warn | `ros_service_caller` | `reason`, `service="…"`, `interface_type="…"`, `requester_identity`, `error="…"`? |  | A service call was refused. `reason` is `shutdown`, `missing_requester_identity`, `interface_type_resolution_failed` (carries `error`), or `requester_inflight_limit_reached`. |
| `service_calls_settled` | info / warn | `ros_service_caller` | `reason`, `count`, `requester_identity`? |  | Pending service calls were failed in bulk. `reason=timeout` is logged at warn; `requester_disconnected` (with `requester_identity`) and `shutdown` at info. `count` is the number of calls. |
| `service_response_dropped` | warn | `ros_service_caller` | `reason`, `service`, `interface_type`, `count` | 5 s, `count` | A service response arrived with no matching pending call (`reason=late_or_unknown_pending_call`). |
| `subscription_create_failed` | warn | `subscription_lease_manager` | `resource`, `kind`, `requester_identity`, `error="…"` |  | Creating a subscription for a requester's demand threw. |
| `subscription_created` | info | `subscription_lease_manager` | `resource`, `kind`, `delivery`, `requester_identity` |  | A new subscription was created for a requester's demand. |
| `subscription_pruned` | info | `subscription_lease_manager` | `resource`, `kind`, `reason` |  | A subscription lost its last lease and was removed (`reason=lease_expired`). |
| `subscription_qos_resolved` | info | `data_track_publisher`, `ros_video_stream` | `resource`, `interface_type`, `publisher_count`, `source`, `reliability`, `durability`, `mixed_reliability`?, `mixed_durability`?, `override_id`? |  | A ROS topic subscription used a QoS other than the default fallback, or publishers disagreed on reliability or durability. Fired by the data-track and video ROS-topic paths. |
| `subscription_registry_shutdown_begin` | info | `subscription_lease_manager` | `subscription_count` |  | The subscription registry began shutting down with subscriptions still active. |
| `subscription_renew_failed` | warn | `subscription_lease_manager` | `resource`, `kind`, `requester_identity`, `error="…"` |  | Renewing a requester's lease on an existing subscription threw. |
| `subscription_status_publish_failed` | warn | `subscription_lease_manager` | `requester_identity`, `session_id="…"`, `error="…"`, `count`? | 5 s, `count` if above 1 | Sending a `lkros.status` packet to a requester failed. |
| `topic_publish_request_failed` | error | `ros_topic_publisher` | `topic="…"`, `requester_identity`, `interface_type`, `error="…"` |  | A validated and authorized topic publish threw while creating the publisher or publishing. |
| `topic_publish_request_rejected` | warn | `ros_topic_publisher` | `reason`, `topic="…"`, `requester_identity`, `error="…"`?, `count`?, `max_topics`?, `interface_type="…"`? | 5 s, `count` if above 1 | A topic publish request was refused. `reason` is `invalid_request`, `forbidden`, or `publisher_cache_full` (with `max_topics`). |
| `topic_publisher_state_changed` | info | `ros_topic_publisher` | `reason`, `cached_publishers` |  | The topic publisher cache was cleared at shutdown (`reason=shutdown`) with `cached_publishers` entries. |
| `unsupported_heartbeat_kind` | warn | `subscription_lease_manager` | `kind="…"`, `name="…"`, `requester_identity`, `count`? | 5 s, `count` if above 1 | A heartbeat named a subscription kind the bridge does not support. |
| `video_pipeline_callback_failed` | error | `gstreamer_video_pipeline` | `callback`, `error="…"` |  | A GStreamer callback of a video stream pipeline threw; the exception was contained. |
| `video_stream_capture_failed` | warn | `video_track_publisher` | `stream_key`, `error="…"` |  | The video pipeline reported a capture failure. |
| `video_stream_frame_captured` | info | `video_track_publisher` | `stream_key`, `track_name`, `width`, `height`, `timestamp_us`, `codec`? |  | First frame delivered to the published video track (once per published track). `codec` is present for passthrough streams. |
| `video_stream_input_codec_changed` | info | `ros_video_stream` | `stream_key`, `topic`, `previous_codec`, `codec` |  | The codec of a `CompressedImage` topic changed; the pipeline is rebuilt. |
| `video_stream_input_layout_changed` | info | `ros_video_stream` | `stream_key`, `topic`, `previous_width`?, `width`?, `previous_height`?, `height`?, `previous_stride`?, `stride`?, `previous_format`?, `format`? |  | The width, height, stride or format of a raw `Image` topic changed; each changed attribute adds `previous_<attribute>` and the new value. |
| `video_stream_passthrough_codec_changed` | warn | `video_track_publisher` | `stream_key`, `published_codec`, `source_codec`, `hint="…"`, `count` | 5 s, `count` | A passthrough source changed codec after the track was published; its frames are dropped. Restart the bridge to publish the new codec. |
| `video_stream_passthrough_discontinuity` | warn | `video_track_publisher` | `stream_key`, `count` | 5 s, `count` | A gap in a passthrough stream was detected; delta frames are discarded until the next key frame. |
| `video_stream_passthrough_feedback_failed` | warn | `video_track_publisher` | `stream_key`, `error="…"`, `count` | 5 s, `count` | Reading encoder feedback (key frame requests, rate control) from LiveKit threw. |
| `video_stream_passthrough_key_frame_stalled` | warn | `video_track_publisher` | `stream_key`, `waited_ms`, `timeout_ms` |  | No key frame arrived within `timeout_ms`; the pipeline is restarted and the timeout doubles up to a cap. |
| `video_stream_passthrough_missing_parameter_sets` | warn | `video_track_publisher` | `stream_key`, `codec`, `hint="…"` |  | A passthrough source sends key frames without codec parameter sets; logged once per stream. |
| `video_stream_passthrough_over_budget` | warn | `video_track_publisher` | `stream_key`, `bitrate_bps`, `target_bitrate_bps` |  | The measured bitrate of a passthrough stream exceeds `target_bitrate_bps`. |
| `video_stream_passthrough_resumed` | info | `video_track_publisher` | `stream_key`, `discarded_frames`, `count` | 5 s, `count` | Frames flow again after the bridge was discarding frames while waiting for a key frame; `discarded_frames` were dropped. |
| `video_stream_passthrough_send_failed` | warn | `video_track_publisher` | `stream_key`, `error="…"`, `count` | 5 s, `count` | LiveKit did not accept an encoded frame; the bridge waits for the next key frame. |
| `video_stream_passthrough_viewer_key_frame_request` | info | `video_track_publisher` | `stream_key`, `count` | 5 s, `count` | A viewer asked LiveKit for a key frame and the bridge is requesting one from the source; `count` is the viewer requests since the last line. |
| `video_stream_passthrough_waiting_for_key_frame` | info | `video_track_publisher` | `stream_key`, `discarded_frames`, `count` | 5 s, `count` | Frames are being discarded until the first key frame; `discarded_frames` is the running total. |
| `video_stream_pipeline_recovery_disabled` | warn | `ros_video_stream` | `stream_key`, `reason="…"`, `count` | 5 s, `count` | The pipeline of a ROS-topic video stream failed and was stopped; the next image message starts a new pipeline. |
| `video_stream_pipeline_recovery_scheduled` | warn | `gstreamer_video_stream` | `stream_key`, `reason="…"`, `restart_delay_ms`, `count`, `hint="…"`?, `offered_caps="…"`? | 5 s, `count` | An other-video pipeline failed; a restart is scheduled after `restart_delay_ms`. `hint` is added for caps mismatches and `offered_caps` when known. |
| `video_stream_push_failed` | warn | `video_track_publisher` | `stream_key`, `error="…"` |  | Pushing a ROS image into the pipeline failed. |
| `video_stream_restart_failed` | warn | `video_track_publisher` | `stream_key`, `error="…"`, `count` | 5 s, `count` | Restarting a video pipeline after a failure threw. |
| `video_stream_sample_unpack_failed` | warn | `video_track_publisher` | `stream_key`, `error="…"` |  | A sample from the video pipeline could not be unpacked. |
| `video_stream_spec_rejected` | warn | `video_stream_spec` | `resource`, `reason`, `interface_type`? |  | A video stream could not be resolved for a topic. `reason` is `no_matching_ros_topic_rule` or `unsupported_ros_interface_type`. |
| `video_stream_track_republished` | info | `video_track_publisher` | `stream_key`, `width`, `height` |  | The video track was republished because the frame width or height changed. |
| `video_track_publish_failed` | warn | `room_connection` | `track_name`, `track_width`, `track_height`, `error="…"` |  | Publishing a video track to LiveKit failed; the exception is rethrown to the caller. |
| `video_track_publish_stale` | warn | `room_connection` | `track_name`, `track_sid` |  | The room changed while a video track was being published; the track is left untracked. |
| `video_track_published` | info | `room_connection` | `track_sid`, `track_name` |  | A video track was published to the room. |
| `video_track_unpublish_failed` | warn | `room_connection` | `track_name`, `track_sid`, `error="…"` |  | Unpublishing a video track threw. |
| `video_track_unpublished` | info | `room_connection` | `track_name`, `track_sid` |  | A video track was unpublished from the room. |

## Rate limiting

Some warnings can repeat quickly, so a number of call sites limit how often they log. The Rate limit
column of the events table says which events do. Two kinds exist:

- Events marked `5 s, ...` are folded by the bridge. The first occurrence logs at once. Later
  occurrences inside the 5 second window are counted and not logged. The next occurrence after the
  window logs a line that stands for all occurrences since the previous line. Folded occurrences
  are only reported when another occurrence follows the window.
  - `5 s, count`: the line always has `count=<n>`, the number of occurrences since the previous
    line, including this one. The first line has `count=1`.
  - `5 s, count if above 1`: the line has `count=<n>` only when more than one occurrence was folded
    into it. A line without `count` stands for a single occurrence.
- Events marked `1 s, no count` (`audio_stream_capture_failed_drop` and
  `audio_stream_publish_failed_retry`) log at most once per second. They drop the repeats and do
  not report how many were dropped.

Each window is independent. It is kept per place in the code that logs the event, so
`livekit_packet_rejected` (three places) and `topic_publish_request_rejected` (four places) have
one window per `reason`. Stream events such as `video_stream_passthrough_resumed` have one window
per stream, `data_track_push_failed` has one per topic, and `executor_task_rejected` has one per
executor queue.

`count` has a different meaning on `executor_pending_tasks_canceled` and `service_calls_settled`:
there it is the number of tasks or calls, and the events are not rate limited.

Events without a rate limit mark can still repeat when the underlying condition repeats, so do not
assume a line is rare because it is a warning.

## Stability

Event names and field keys are a contract for anyone who searches or alerts on them.

- Adding an event, adding a field to an event, or adding a new `reason` value is not breaking.
  Parsers should ignore events and fields they do not know.
- Renaming or removing an event or a field, or changing an event's level, is breaking. It is
  called out in the release notes with a migration note, like the other breaking changes described
  under [Releasing](../DEVELOPING.md#releasing) in `DEVELOPING.md`.
- The text of `error` and `hint` fields is meant for people. It comes from exceptions and libraries
  and can change, so do not match on it.

## Diagnostics

Besides the logs, the node publishes a `diagnostic_msgs/DiagnosticArray` on `/diagnostics` once per
second and on every connection state change. It has one status, named
`livekit_ros2_bridge: connection`, whose level is `OK` when the bridge is connected, `WARN` while
it is reconnecting, and `ERROR` when it is disconnected. See
[Diagnostics](./configuration.md#diagnostics) in the configuration guide.
