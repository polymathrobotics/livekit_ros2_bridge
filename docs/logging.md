# Logging

This document describes the log lines `livekit_ros2_bridge` writes: their format, what each level
means, and the events the bridge emits. It is written for people who read the logs, search them, or
build alerts on them. Event names and field keys are a stable contract; the
[Stability](#stability) section says exactly what is and is not covered.

## Line format

The bridge logs through the ROS logging system, which adds its own prefix. With the default console
format a line looks like this:

```text
[WARN] [1767312000.123456789] [livekit_ros2_bridge.rpc_router]: event=rpc_request_rejected method=ros2.service.call request_id=7f3c2a requester_identity=operator-1 reason=forbidden service=/restricted/srv
```

After the ROS prefix, the message starts with `event=<name>` and is followed by space-separated
`key=value` fields. Event names and field keys are `snake_case`. The prefix itself depends on your
ROS logging configuration, for example `RCUTILS_CONSOLE_OUTPUT_FORMAT`. Parsers should look fields
up by key, not by position.

Numbers are written as is, booleans as `true` and `false`, and enum values by name, such as
`state=Reconnecting`.

Lines from different threads are not ordered by cause. `debug` lines exist only when that level is
enabled for their logger. Log lines can contain client-supplied strings, identities and URLs, so
keep that in mind before sharing logs.

### Values

Most values are identifier-like and written bare: names, identities, ids, URLs, numbers and enum
names. Free text is written in double quotes and escaped. The quoted keys are:

- `error`, `hint` and `offered_caps`, on every event that carries them
- `reason` on `audio_stream_pipeline_recovery_scheduled`, `video_stream_pipeline_recovery_scheduled`,
  `video_stream_pipeline_recovery_disabled` and `audio_out_sink_restart_scheduled`
- `kind` and `name` on `unsupported_heartbeat_kind`
- `track_name` on `audio_out_reader_started`, `audio_out_track_ignored`, `remote_track_published`
  and `remote_track_unpublished`

The same key can be quoted in one event and bare in another (`reason` and `track_name` are bare on
most events), and a quoted key can still be bare when it holds a placeholder. A parser must accept
both forms for every key.

A placeholder is written bare in place of a value:

- `<unknown>` for a missing or empty value where the event gives one a placeholder, such as an empty
  `error` on some events or the `request_field` of `invalid_publish_request`. An empty value where
  there is no placeholder is written `""` if the key is quoted, and `key=` if it is bare
- `<absent>` for a `session_id` that the client did not send or sent empty, and for the `name` of
  `unsupported_heartbeat_kind` when the client did not send one (an empty `name` is written `""`)
- `<null>` for a null string pointer
- `unknown_exception` for an `error` when there was no exception or it was not a standard one. It
  is bare on most events, but quoted (`error="unknown_exception"`) on the `*_sample_unpack_failed`
  and `*_stream_capture_failed` events of the audio and video track publishers

A few bare string fields have no placeholder, so an empty string is written as `key=` with nothing
after it. A quoted empty string is `""`.

Inside quotes, `\"` and `\\` stand for a quote and a backslash, and `\n`, `\r` and `\t` for newline,
carriage return and tab. Every other byte below 0x20, and DEL (0x7f), is written as `\xNN` with two
lowercase hex digits, such as `\x1b`. Bytes of 0x80 and above, which is non-ASCII UTF-8, pass through
unchanged.

Bare strings are not escaped. Participant and requester identities, topic and service names,
request ids, session ids and URLs are written as is, and a client can choose some of them, so they
can contain spaces, `=` or control characters. Do not assume a bare value is safe to split on.

A tokenizer for a line, after the ROS prefix, that handles both forms:

```python
import re

FIELD = re.compile(r'([a-z0-9_]+)=("(?:[^"\\]|\\.)*"|\S*)')
```

The regex returns raw tokens. For a quoted token, drop the surrounding quotes and decode the escapes
listed above. Ignore lines that do not contain `event=`, since other components can write to the same
console stream.

For example, this line has a quoted `error`, which contains spaces and `=`, and a bare `requester_identity`:

```text
[WARN] [1767312000.123456789] [livekit_ros2_bridge.ros_topic_publisher]: event=topic_publish_request_rejected reason=invalid_request topic=/cmd_vel requester_identity=operator-1 interface_type=geometry_msgs/msg/Twist error="type mismatch expected=geometry_msgs/msg/TwistStamped got=geometry_msgs/msg/Twist" count=3
```

## Logger names and levels

Every component logger is named `livekit_ros2_bridge.<component>`. In the Logger column of the
events table, `x` stands for the logger `livekit_ros2_bridge.x`. `(node)` is the node's own logger,
which is named after the node (`livekit_ros2_bridge` by default, with the namespace prefix when the
node runs in a namespace). ROS lets you change the level of one logger at startup. Component
loggers are children of the logger named `livekit_ros2_bridge`, so setting a level on that name
changes every component logger, while setting it on one component changes only that component. In a
namespace the node logger gets the namespace prefix and is not one of those children:

```bash
# One component
ros2 run livekit_ros2_bridge livekit_ros2_bridge_node --ros-args \
  --log-level livekit_ros2_bridge.rpc_router:=debug

# The node logger and every component logger, when the node has its default name and no namespace
ros2 run livekit_ros2_bridge livekit_ros2_bridge_node --ros-args \
  --log-level livekit_ros2_bridge:=debug
```

## Levels

| Level | Meaning in this bridge |
| --- | --- |
| `error` | The bridge could not do something it needs, such as start, handle a request it accepted, or keep a component running |
| `warn` | A request or packet the bridge refused, or something degraded that the bridge recovers from or carries on after |
| `info` | Lifecycle and state changes, and notices about streaming |
| `debug` | Detail that is only useful when diagnosing a problem |

The level says how the bridge handled an event, not who caused it. A client that sends bad requests
produces `warn` lines, and a client request or a remote service can also cause `error` lines, so an
`error` line does not by itself mean a fault in the bridge.

The level does not say whether the line has an `error` field either. Many `warn` events carry an
`error` field, and some `error` events do not, so alert on the event name and level rather than on
the presence of `error=`.

One failure can log more than one line, so count events with this in mind:

- A service call that fails to start logs `service_call_failed` (error), and the RPC router then logs
  `rpc_request_failed` (error) for the same request.
- A service call the bridge refuses logs `service_call_rejected` (warn). For
  `interface_type_resolution_failed` the router then logs a warn `rpc_request_rejected`. For
  `requester_inflight_limit_reached` and `shutdown` it logs an error `rpc_request_failed`, so a
  client that hits the per-requester call limit also produces an error line.
- A service call that times out logs `service_calls_settled` (warn), and then an error
  `rpc_request_failed` for each call.
- A configuration failure logs `node_config_load_failed` and then `node_startup_failed`.

Only the router lines carry `request_id`, so match the service caller line to them on
`requester_identity` and the time.

## Events

The table lists the events the bridge emits, sorted by name. The Logger column uses the names
described under [Logger names and levels](#logger-names-and-levels), and `(node)` is the node's own
logger. In the Level column, a cell such as `info / warn` means the level depends on the case, and
the Notes column says which. In the Fields column:

- a key ending in `?` is not on every line of the event: it is present only in some cases, or only
  at some of the places that log the event. A key without `?` is always present; where an empty
  value gets a placeholder, the value is `<unknown>` or `<absent>` (see [Values](#values))
- `count` is explained under [Rate limiting](#rate-limiting)

Where an event is logged from several places with different fields or levels, the row shows the
union and the Notes column says which case is which.

| Event | Level | Logger | Fields | Notes |
| --- | --- | --- | --- | --- |
| `audio_out_enabled` | info | `(node)` |  |  |
| `audio_out_first_frame` | info | `audio_out` | `reader_id`, `track_sid`, `sample_rate`, `channels`, `samples_per_channel`, `sink_bound` | `sink_bound` says whether this reader owns the sink yet. |
| `audio_out_read_failed` | error | `audio_out` | `reader_id`, `track_sid`, `error` |  |
| `audio_out_reader_failed` | error | `audio_out` | `reader_id`, `track_sid`, `error` |  |
| `audio_out_reader_start_failed` | warn | `audio_out` | `track_sid`, `error` |  |
| `audio_out_reader_started` | info | `audio_out` | `reader_id`, `track_sid`, `track_name`, `participant_identity` |  |
| `audio_out_reader_stopped` | info | `audio_out` | `reader_id`, `track_sid`, `frames_received` |  |
| `audio_out_reader_stopping` | info | `audio_out` | `track_sid`, `reason` | `reason` is `track_unpublished`, `track_unsubscribed`, `subscription_failed`, or `participant_disconnected`. |
| `audio_out_sink_callback_failed` | error | `audio_out_sink` | `callback`, `error` | `callback` is `bus_sync_handler`. |
| `audio_out_sink_frame_dropped` | debug | `audio_out_sink` | `reader_id`, `owner_id` | Frames from a reader that does not own the sink are dropped; logged when the dropped reader changes. |
| `audio_out_sink_push_failed` | warn | `audio_out_sink` | `reason`, `flow_return`? | `reason` is `buffer_alloc_failed`, `buffer_map_failed`, or `push_return` (with `flow_return`, the GStreamer flow return as a bare integer). |
| `audio_out_sink_restart_failed` | warn | `audio_out_sink` | `error`, `count` |  |
| `audio_out_sink_restart_scheduled` | warn | `audio_out_sink` | `reason`, `restart_delay_ms` | `reason` is free text. |
| `audio_out_sink_start_failed` | warn | `audio_out_sink` | `error` |  |
| `audio_out_sink_started` | info | `audio_out_sink` | `caps` | `caps` is a GStreamer caps string written bare; it contains `,` and `=`. |
| `audio_out_stream_create_failed` | warn | `audio_out` | `track_sid`, `error` |  |
| `audio_out_subscribe_failed` | warn | `audio_out` | `participant_identity`, `track_sid` | The cause is usually logged as `remote_track_subscribe_failed`; it is not when the identity or track SID is empty. |
| `audio_out_subscription_failed` | warn | `audio_out` | `participant_identity`, `track_sid`, `error` |  |
| `audio_out_track_ignored` | debug | `audio_out` | `reason`, `track_sid`, `track_name` | `reason` is `not_audio_out`. |
| `audio_pipeline_callback_failed` | error | `gstreamer_audio_pipeline` | `callback`, `error` | `callback` is `new_sample` or `bus_sync_handler`. |
| `audio_stream_capture_failed` | warn | `audio_track_publisher` | `stream_key`, `error` |  |
| `audio_stream_capture_failed_drop` | warn | `audio_track_publisher` | `stream_key`, `track_name`, `error` | Handing a frame to LiveKit failed, for example under backpressure; the frame is dropped and the stream stays up. |
| `audio_stream_frame_captured` | info | `audio_track_publisher` | `stream_key`, `track_name`, `sample_rate`, `channels` | Logged once after each publish of the track. |
| `audio_stream_pipeline_recovery_scheduled` | warn | `gstreamer_audio_stream` | `stream_key`, `reason`, `restart_delay_ms`, `count` | `reason` is free text. |
| `audio_stream_publish_failed_retry` | warn | `audio_track_publisher` | `stream_key`, `track_name`, `error` | Publishing the audio track failed; the frame is dropped and the publish is retried after a backoff. |
| `audio_stream_restart_failed` | warn | `audio_track_publisher` | `stream_key`, `error`, `count` |  |
| `audio_stream_sample_unpack_failed` | warn | `audio_track_publisher` | `stream_key`, `error` |  |
| `audio_track_publish_failed` | warn | `room_connection` | `track_name`, `track_sample_rate`, `track_channels`, `error` |  |
| `audio_track_publish_stale` | warn | `room_connection` | `track_name`, `track_sid` | The room changed while the track was being published; the track is left untracked. |
| `audio_track_published` | info | `room_connection` | `track_sid`, `track_name` |  |
| `audio_track_unpublish_failed` | warn | `room_connection` | `track_name`, `track_sid`, `error` |  |
| `audio_track_unpublished` | info | `room_connection` | `track_name`, `track_sid` |  |
| `byte_stream_send_failed` | warn | `room_connection` | `topic`, `destination_identity`, `error` |  |
| `byte_stream_send_skipped` | warn | `room_connection` | `topic`, `reason` | `reason` is `local_participant_unavailable`. |
| `connection_state_changed` | info | `(node)` | `state` | `state` is `Connected`, `Reconnecting`, or `Disconnected`. |
| `connection_watchdog_recovered` | info | `(node)` | `unhealthy_duration_seconds` | The connection watchdog events appear only when the watchdog is enabled. |
| `connection_watchdog_shutdown` | error | `(node)` | `shutdown_reason`, `recovery_timeout_seconds` | `shutdown_reason` is `recovery_timeout`. The process exits with a failure status shortly after this line, so later lines may be lost. Only when the watchdog is enabled (`health.watchdog.enabled`, on by default; see [configuration](configuration.md)). |
| `connection_watchdog_unhealthy` | info / warn | `(node)` | `reason`?, `connection_state`?, `recovery_timeout_seconds` | Logged at info with `reason=startup_connect_pending` at startup, and at warn with `connection_state` when the connection leaves `Connected`. At most one per outage, and only when the watchdog is enabled. |
| `data_track_publish_failed` | warn | `data_track_publisher`, `room_connection` | `resource`?, `interface_type`?, `track_name`, `reason`?, `sdk_error_code`?, `error`? | From the data track publisher: subscribing failed (`resource`, `interface_type`, `error`). From the room connection: `reason` is `local_participant_unavailable` or `null_track`, or `sdk_error_code` and `error` carry the SDK failure. |
| `data_track_published` | info | `room_connection` | `track_name`, `track_sid` |  |
| `data_track_push_failed` | warn | `data_track_publisher` | `resource`, `track_name`, `sdk_error_code`, `error`, `count` | `sdk_error_code` is an SDK enum name; the values come from the SDK and are not covered by [Stability](#stability). |
| `data_track_unpublish_failed` | warn | `room_connection` | `track_name`, `track_sid`, `error` |  |
| `data_track_unpublished` | info | `room_connection` | `track_name`, `track_sid` |  |
| `echo_once_send_failed` | warn | `subscription_lease_manager` | `resource`, `requester_identity`, `error`, `count` | Dispatching an echo-once reply failed; the client is told to retry. |
| `executor_pending_tasks_canceled` | warn | `ros_executor_queue` | `count` | `count` is the number of tasks canceled. Not rate limited. |
| `executor_task_failed` | error | `ros_executor_queue` | `error` |  |
| `executor_task_rejected` | warn | `ros_executor_queue` | `reason`, `count` | Work submitted after shutdown was rejected (`reason=shutdown`). |
| `executor_wake_failed` | error | `ros_executor_queue` | `error` |  |
| `heartbeat_client_session_conflict` | warn | `subscription_lease_manager` | `requester_identity`, `session_id`, `existing_requester_identity`, `count` | A heartbeat reused a `session_id` that is leased to a different requester; the heartbeat is ignored. |
| `heartbeat_dropped` | warn | `subscription_lease_manager` | `reason`, `session_id`, `count` | `reason` is `anonymous_requester_without_resolvable_client_session`: a heartbeat without a requester identity could not be tied to a live client session. |
| `livekit_initialize_failed` | error | `room_connection` |  |  |
| `livekit_packet_dropped` | warn | `(node)` | `reason`, `topic`, `requester_identity`, `count` | A data packet arrived on an unsupported topic (`reason=unsupported_topic`). |
| `livekit_packet_rejected` | warn | `ros_topic_publisher`, `subscription_lease_manager` | `reason`, `requester_identity`?, `request_field`?, `error`?, `count` | `reason` is `missing_requester_identity` (no `requester_identity`, `request_field` or `error`), `invalid_publish_request` (publish topic; `request_field` is always present and is `<unknown>` when no field is named), or `invalid_heartbeat` (heartbeat topic; `request_field` only when the error names a field). |
| `node_config_load_failed` | error | `runtime_config` | `stage`, `error` | `stage` is `parameters_interface_validation`, `parameter_snapshot`, `livekit_config`, `health_config`, `access_policy`, `subscription_qos_config`, `video_config`, `audio_config`, or `audio_output_config`. The node does not start; it is followed by `node_startup_failed`. |
| `node_shutdown_start` | info | `(node)` |  |  |
| `node_startup` | info | `(node)` | `version`, `protocol_version` |  |
| `node_startup_failed` | error | `(node)` | `error` | The node does not start. |
| `remote_track_published` | info | `audio_out` | `participant_identity`, `track_sid`, `track_name` | Only for the track the bridge plays as audio output. |
| `remote_track_snapshot_failed` | error | `room_connection` | `reason` | `reason` is `outside_room_event`. |
| `remote_track_subscribe_failed` | warn / error | `room_connection` | `reason`?, `participant_identity`, `track_sid`, `error`? | `reason=outside_room_event` is logged at error; `reason=publication_unavailable` and an SDK `error` are logged at warn. |
| `remote_track_unpublished` | info | `audio_out` | `participant_identity`, `track_sid`, `track_name` | Only for the track the bridge plays as audio output. |
| `room_connect_failed` | error | `room_connection` | `reason`, `url`, `token_present`, `error`? | `reason` is `connect_returned_false`, `exception` (with `error`), or `local_participant_unavailable`. |
| `room_connected` | info | `room_connection` | `url`, `room_sid`, `room_name` |  |
| `room_disconnected` | warn | `room_connection` | `disconnect_reason` | `disconnect_reason` is the SDK's reason name. |
| `room_eos` | warn | `room_connection` |  | The bridge treats the room as disconnected. |
| `room_moved` | info | `room_connection` | `room_sid` |  |
| `room_reconnected` | info | `room_connection` | `room_sid` |  |
| `room_reconnecting` | warn | `room_connection` | `room_sid` |  |
| `room_sid_changed` | info | `room_connection` | `room_sid` |  |
| `rpc_method_registration_failed` | error | `room_connection` | `method`, `error` |  |
| `rpc_method_unregistration_failed` | error | `room_connection` | `method`, `error` |  |
| `rpc_request_failed` | error | `room_connection`, `rpc_router` | `method`, `request_id`, `requester_identity`, `service`?, `error` | A handler failed for a reason other than request validation; a client request or a remote service call (for example one that timed out) can trigger it. The client receives an internal error. |
| `rpc_request_rejected` | warn | `rpc_router` | `method`, `request_id`, `requester_identity`, `reason`, `request_field`?, `service`?, `resource`?, `error`? | `reason` is `unauthorized` (no caller identity), `forbidden` (access policy; `service` or `resource` is set), or `invalid_request` (validation; `request_field` names the offending field when known). |
| `service_call_failed` | error | `ros_service_caller` | `reason`, `service`, `interface_type`, `requester_identity`, `error` | `reason=start_failed`. Creating the service client, building the request or sending it failed for an accepted call; a client request can trigger it, for example a body that does not fit the interface. A malformed service name is rejected earlier and logs `rpc_request_rejected` instead. |
| `service_call_rejected` | warn | `ros_service_caller` | `reason`, `service`, `interface_type`, `requester_identity`, `error`? | `reason` is `shutdown`, `missing_requester_identity`, `interface_type_resolution_failed` (carries `error`), or `requester_inflight_limit_reached`. |
| `service_calls_settled` | info / warn | `ros_service_caller` | `reason`, `count`, `requester_identity`? | Pending calls were failed in bulk. `reason=timeout` is logged at warn; `requester_disconnected` (with `requester_identity`) and `shutdown` at info. `count` is the number of calls. Not rate limited. |
| `service_response_dropped` | warn | `ros_service_caller` | `reason`, `service`, `interface_type`, `count` | A response arrived with no matching pending call (`reason=late_or_unknown_pending_call`). |
| `subscription_create_failed` | warn | `subscription_lease_manager` | `resource`, `kind`, `requester_identity`, `error` | `kind` has the values listed for `subscription_created`. |
| `subscription_created` | info | `subscription_lease_manager` | `resource`, `kind`, `delivery`, `requester_identity` | `kind` is `Topic`, `OtherVideo`, or `OtherAudio`; `delivery` is `Data`, `Video`, or `Audio`. |
| `subscription_pruned` | info | `subscription_lease_manager` | `resource`, `kind`, `reason` | A subscription lost its last lease (`reason=lease_expired`). `kind` has the values listed for `subscription_created`. |
| `subscription_qos_resolved` | info | `data_track_publisher`, `ros_video_stream` | `resource`, `interface_type`, `publisher_count`, `source`, `reliability`, `durability`, `mixed_reliability`?, `mixed_durability`?, `override_id`? | A QoS other than the default was used, or publishers disagreed on reliability or durability. `source` is `Fallback`, `PublisherQos`, or `Override`; `reliability` and `durability` are ROS QoS policy names. |
| `subscription_registry_shutdown_begin` | info | `subscription_lease_manager` | `subscription_count` | Logged only when the registry is not empty. |
| `subscription_renew_failed` | warn | `subscription_lease_manager` | `resource`, `kind`, `requester_identity`, `error` | `kind` has the values listed for `subscription_created`. |
| `subscription_status_publish_failed` | warn | `subscription_lease_manager` | `requester_identity`, `session_id`, `error`, `count` |  |
| `topic_publish_request_failed` | error | `ros_topic_publisher` | `topic`, `requester_identity`, `interface_type`, `error` | Creating the publisher or publishing for an accepted request threw; a client request can trigger it. |
| `topic_publish_request_rejected` | warn | `ros_topic_publisher` | `reason`, `topic`, `requester_identity`, `max_topics`?, `interface_type`?, `error`?, `count` | `reason` is `invalid_request`, `forbidden`, or `publisher_cache_full` (with `max_topics`). |
| `topic_publisher_state_changed` | info | `ros_topic_publisher` | `reason`, `cached_publishers` | `reason=shutdown`; `cached_publishers` is the number of cached publishers. Logged only when the cache is not empty. |
| `unsupported_heartbeat_kind` | warn | `subscription_lease_manager` | `kind`, `name`, `requester_identity`, `count` | `kind` and `name` are client-supplied and quoted; `name` is `<absent>` when missing. |
| `video_pipeline_callback_failed` | error | `gstreamer_video_pipeline` | `callback`, `error` | `callback` is `new_sample` or `bus_sync_handler`. |
| `video_stream_capture_failed` | warn | `video_track_publisher` | `stream_key`, `error` |  |
| `video_stream_frame_captured` | info | `video_track_publisher` | `stream_key`, `track_name`, `codec`?, `width`, `height`, `timestamp_us` | Logged once after each (re)publish of the track; a raw stream republishes when the frame size changes. `codec` is present for passthrough streams. |
| `video_stream_input_codec_changed` | info | `ros_video_stream` | `stream_key`, `topic`, `previous_codec`, `codec` |  |
| `video_stream_input_layout_changed` | info | `ros_video_stream` | `stream_key`, `topic`, `previous_width`?, `width`?, `previous_height`?, `height`?, `previous_stride`?, `stride`?, `previous_format`?, `format`? | Each changed attribute adds `previous_<attribute>` and the new value. |
| `video_stream_passthrough_codec_changed` | warn | `video_track_publisher` | `stream_key`, `published_codec`, `source_codec`, `hint`, `count` | The frames are dropped; restart the bridge to publish the new codec. `hint` is free text. |
| `video_stream_passthrough_discontinuity` | warn | `video_track_publisher` | `stream_key`, `count` | A gap was detected. Unless the frame is a key frame, delta frames are discarded until the next key frame. |
| `video_stream_passthrough_feedback_failed` | warn | `video_track_publisher` | `stream_key`, `error`, `count` |  |
| `video_stream_passthrough_key_frame_stalled` | warn | `video_track_publisher` | `stream_key`, `waited_ms`, `timeout_ms` |  |
| `video_stream_passthrough_missing_parameter_sets` | warn | `video_track_publisher` | `stream_key`, `codec`, `hint` | Logged once per track publisher object; republishing does not reset it. `hint` is free text. |
| `video_stream_passthrough_over_budget` | warn | `video_track_publisher` | `stream_key`, `bitrate_bps`, `target_bitrate_bps` |  |
| `video_stream_passthrough_resumed` | info | `video_track_publisher` | `stream_key`, `discarded_frames`, `count` | `discarded_frames` were dropped while waiting for a key frame. |
| `video_stream_passthrough_send_failed` | warn | `video_track_publisher` | `stream_key`, `error`, `count` |  |
| `video_stream_passthrough_viewer_key_frame_request` | info | `video_track_publisher` | `stream_key`, `count` | `count` is the number of viewer-triggered key frame requests passed on to the source since the last line; requests the key frame throttle holds back are not counted. |
| `video_stream_passthrough_waiting_for_key_frame` | info | `video_track_publisher` | `stream_key`, `discarded_frames`, `count` | `discarded_frames` is the running total. |
| `video_stream_pipeline_recovery_disabled` | warn | `ros_video_stream` | `stream_key`, `reason`, `count` | The next image message starts a new pipeline. `reason` is free text. |
| `video_stream_pipeline_recovery_scheduled` | warn | `gstreamer_video_stream` | `stream_key`, `reason`, `restart_delay_ms`, `count`, `hint`?, `offered_caps`? | `reason` is free text. `hint` is added for caps mismatches and `offered_caps` when known. |
| `video_stream_push_failed` | warn | `video_track_publisher` | `stream_key`, `error` |  |
| `video_stream_restart_failed` | warn | `video_track_publisher` | `stream_key`, `error`, `count` |  |
| `video_stream_sample_unpack_failed` | warn | `video_track_publisher` | `stream_key`, `error` |  |
| `video_stream_spec_rejected` | warn | `video_stream_spec` | `resource`, `interface_type`?, `reason` | `reason` is `no_matching_ros_topic_rule` or `unsupported_ros_interface_type`. |
| `video_stream_track_republished` | info | `video_track_publisher` | `stream_key`, `width`, `height` |  |
| `video_track_publish_failed` | warn | `room_connection` | `track_name`, `track_width`, `track_height`, `error` |  |
| `video_track_publish_stale` | warn | `room_connection` | `track_name`, `track_sid` |  |
| `video_track_published` | info | `room_connection` | `track_sid`, `track_name` |  |
| `video_track_unpublish_failed` | warn | `room_connection` | `track_name`, `track_sid`, `error` |  |
| `video_track_unpublished` | info | `room_connection` | `track_name`, `track_sid` |  |

## Rate limiting

Each rate-limited call site has its own throttle, kept per stream, publisher or other object
instance, so one flood never hides another. There is no shared window per event name or per client.
The first occurrence at a site logs at once. After that the site logs at most once per window, about
5 s, and `count` is the number of occurrences at that site since its previous line, including this
one, from all clients. The other fields describe only the occurrence that was logged.

A burst that ends inside a window is never reported, because counts are only added to a later line.
The sum of `count` values is therefore a lower bound, so do not alert on exact counts. The window
length is an implementation detail.

Most events that carry `count` follow this rule. The exceptions are:

- `executor_pending_tasks_canceled` and `service_calls_settled` carry a `count` that is a number of
  tasks or calls, and are not rate limited.
- `audio_stream_capture_failed_drop` and `audio_stream_publish_failed_retry` have no `count`. They
  share one 1 s window per publisher.

Other events without a `count` can repeat as fast as the underlying condition does, up to frame
rate, so alert on a rate rather than on a single occurrence, and do not assume a line is rare
because it is a warning.

## Stability

Event names and field keys are a contract for operators and for tools that read the bridge's logs.
It is not part of the LiveKit protocol: [`protocol.md`](./protocol.md) treats logging as an
operational concern that protocol clients must not rely on.

Covered, so renaming or removing one is a breaking change that is called out in the release notes
with a migration note:

- an event name
- a field key
- an enumerated value of a field, such as a `reason`, as listed in this document
- the level of an event as documented in its row. Where a row shows several levels, such as
  `info / warn`, the contract is that set of levels.

Not covered, and free to change in any release:

- free-text values: `error`, `hint`, `offered_caps`, `caps`, and the free-text `reason` on
  `audio_stream_pipeline_recovery_scheduled`, `video_stream_pipeline_recovery_scheduled`,
  `video_stream_pipeline_recovery_disabled` and `audio_out_sink_restart_scheduled`
- logger names
- rate-limit windows, and the exact meaning of `count`
- the order of lines across threads

Adding an event, a field or an enumerated value is not breaking. Parsers should ignore events,
fields and enumerated values they do not know, including unknown `reason` values.
