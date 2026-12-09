# Logging

This document describes the log lines `livekit_ros2_bridge` writes: their format, what each level
means, and the events the bridge emits. It is written for people who read the logs, search them, or
build alerts on them.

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

### Values

A value may be written in double quotes, with a backslash escaping the quote, backslash, newline,
carriage return and tab. `error` and `hint` are free text from exceptions and libraries: they are
always written quoted, and you should not match on them. `<unknown>` and `<absent>` stand in for
missing values.

## Loggers

The Logger column of the events table names the logger. The node logger is shown as `(node)`. It is
named after the node, with the namespace prefix when the node runs in a namespace, so a
`--log-level livekit_ros2_bridge:=...` filter does not reach it under a namespace. ROS lets you
change the level of one logger at startup:

```bash
ros2 run livekit_ros2_bridge livekit_ros2_bridge_node --ros-args \
  --log-level livekit_ros2_bridge.rpc_router:=debug
```

## Levels

| Level | Meaning in this bridge |
| --- | --- |
| `error` | Something failed with an exception, or the bridge could not do something it needs |
| `warn` | A request or packet the bridge refused, or something degraded that the bridge recovers from or carries on after |
| `info` | Lifecycle and state changes, and notices about streaming |
| `debug` | Detail that is only useful when diagnosing a problem |

The level says how the bridge handled an event, not who caused it. A client that sends bad requests
produces `warn` lines, and a client request or a remote service can also cause `error` lines, so an
`error` line does not by itself mean a fault in the bridge.

## Events

The table lists the events the bridge emits, sorted by name. In the Fields column:

- a key ending in `?` is conditional: it is present only in some cases, or only at some of the
  places that log the event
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
| `audio_out_sink_callback_failed` | error | `audio_out_sink` | `callback`, `error` |  |
| `audio_out_sink_frame_dropped` | debug | `audio_out_sink` | `reader_id`, `owner_id` | Frames from a reader that does not own the sink are dropped; logged when the dropped reader changes. |
| `audio_out_sink_push_failed` | warn | `audio_out_sink` | `reason`, `flow_return`? | `reason` is `buffer_alloc_failed`, `buffer_map_failed`, or `push_return` (with `flow_return`). |
| `audio_out_sink_restart_failed` | warn | `audio_out_sink` | `error`, `count` |  |
| `audio_out_sink_restart_scheduled` | warn | `audio_out_sink` | `reason`, `restart_delay_ms` |  |
| `audio_out_sink_start_failed` | warn | `audio_out_sink` | `error` |  |
| `audio_out_sink_started` | info | `audio_out_sink` | `caps` |  |
| `audio_out_stream_create_failed` | warn | `audio_out` | `track_sid`, `error` |  |
| `audio_out_subscribe_failed` | warn | `audio_out` | `participant_identity`, `track_sid` | The cause is logged as `remote_track_subscribe_failed`. |
| `audio_out_subscription_failed` | warn | `audio_out` | `participant_identity`, `track_sid`, `error` |  |
| `audio_out_track_ignored` | debug | `audio_out` | `reason`, `track_sid`, `track_name` |  |
| `audio_pipeline_callback_failed` | error | `gstreamer_audio_pipeline` | `callback`, `error` |  |
| `audio_stream_capture_failed` | warn | `audio_track_publisher` | `stream_key`, `error` |  |
| `audio_stream_capture_failed_drop` | warn | `audio_track_publisher` | `stream_key`, `track_name`, `error` | Handing a frame to LiveKit failed, for example under backpressure; the frame is dropped and the stream stays up. |
| `audio_stream_frame_captured` | info | `audio_track_publisher` | `stream_key`, `track_name`, `sample_rate`, `channels` | Logged once per published track. |
| `audio_stream_pipeline_recovery_scheduled` | warn | `gstreamer_audio_stream` | `stream_key`, `reason`, `restart_delay_ms`, `count` |  |
| `audio_stream_publish_failed_retry` | warn | `audio_track_publisher` | `stream_key`, `track_name`, `error` | Publishing the audio track failed on the first frame; the publish is retried. |
| `audio_stream_restart_failed` | warn | `audio_track_publisher` | `stream_key`, `error`, `count` |  |
| `audio_stream_sample_unpack_failed` | warn | `audio_track_publisher` | `stream_key`, `error` |  |
| `audio_track_publish_failed` | warn | `room_connection` | `track_name`, `track_sample_rate`, `track_channels`, `error` |  |
| `audio_track_publish_stale` | warn | `room_connection` | `track_name`, `track_sid` | The room changed while the track was being published; the track is left untracked. |
| `audio_track_published` | info | `room_connection` | `track_sid`, `track_name` |  |
| `audio_track_unpublish_failed` | warn | `room_connection` | `track_name`, `track_sid`, `error` |  |
| `audio_track_unpublished` | info | `room_connection` | `track_name`, `track_sid` |  |
| `byte_stream_send_failed` | warn | `room_connection` | `topic`, `destination_identity`, `error` |  |
| `byte_stream_send_skipped` | warn | `room_connection` | `topic`, `reason` | The local participant was unavailable. |
| `connection_state_changed` | info | `(node)` | `state` | `state` is `Connected`, `Reconnecting`, or `Disconnected`. |
| `connection_watchdog_recovered` | info | `(node)` | `unhealthy_duration_seconds` |  |
| `connection_watchdog_shutdown` | error | `(node)` | `shutdown_reason`, `recovery_timeout_seconds` | The process exits with a failure status shortly after this line. |
| `connection_watchdog_unhealthy` | info / warn | `(node)` | `reason`?, `connection_state`?, `recovery_timeout_seconds` | Logged at info with `reason=startup_connect_pending` at startup, and at warn with `connection_state` when the connection leaves `Connected`. |
| `data_track_publish_failed` | warn | `data_track_publisher`, `room_connection` | `resource`?, `interface_type`?, `track_name`, `reason`?, `sdk_error_code`?, `error`? | From the ROS topic publisher: subscribing failed (`resource`, `interface_type`). From the room connection: `reason` is `local_participant_unavailable` or `null_track`, or `sdk_error_code` and `error` carry the SDK failure. |
| `data_track_published` | info | `room_connection` | `track_name`, `track_sid` |  |
| `data_track_push_failed` | warn | `data_track_publisher` | `resource`, `track_name`, `sdk_error_code`, `error`, `count` |  |
| `data_track_unpublish_failed` | warn | `room_connection` | `track_name`, `track_sid`, `error` |  |
| `data_track_unpublished` | info | `room_connection` | `track_name`, `track_sid` |  |
| `echo_once_send_failed` | warn | `subscription_lease_manager` | `resource`, `requester_identity`, `error`, `count` | Dispatching an echo-once reply failed; the client is told to retry. |
| `executor_pending_tasks_canceled` | warn | `ros_executor_queue` | `count` | `count` is the number of tasks canceled. Not rate limited. |
| `executor_task_failed` | error | `ros_executor_queue` | `error` |  |
| `executor_task_rejected` | warn | `ros_executor_queue` | `reason`, `count` | Work submitted after shutdown was rejected (`reason=shutdown`). |
| `executor_wake_failed` | error | `ros_executor_queue` | `error` |  |
| `heartbeat_client_session_conflict` | warn | `subscription_lease_manager` | `requester_identity`, `session_id`, `existing_requester_identity`, `count` | A heartbeat reused a `session_id` that is leased to a different requester; the heartbeat is ignored. |
| `heartbeat_dropped` | warn | `subscription_lease_manager` | `reason`, `session_id`, `count` | A heartbeat without a requester identity could not be tied to a live client session. |
| `livekit_initialize_failed` | error | `room_connection` |  |  |
| `livekit_packet_dropped` | warn | `(node)` | `reason`, `topic`, `requester_identity`, `count` | A data packet arrived on an unsupported topic (`reason=unsupported_topic`). |
| `livekit_packet_rejected` | warn | `ros_topic_publisher`, `subscription_lease_manager` | `reason`, `requester_identity`?, `request_field`?, `error`?, `count` | `reason` is `missing_requester_identity` or `invalid_publish_request` (publish topic), or `invalid_heartbeat` (heartbeat topic). |
| `node_config_load_failed` | error | `runtime_config` | `stage`, `error` | The node does not start. |
| `node_shutdown_start` | info | `(node)` |  |  |
| `node_startup` | info | `(node)` | `version`, `protocol_version` |  |
| `node_startup_failed` | error | `(node)` | `error` | The node does not start. |
| `remote_track_published` | info | `audio_out` | `participant_identity`, `track_sid`, `track_name` |  |
| `remote_track_snapshot_failed` | error | `room_connection` | `reason` | `reason` is `outside_room_event`. |
| `remote_track_subscribe_failed` | warn / error | `room_connection` | `reason`?, `participant_identity`, `track_sid`, `error`? | `reason=outside_room_event` is logged at error; `reason=publication_unavailable` and an SDK `error` are logged at warn. |
| `remote_track_unpublished` | info | `audio_out` | `participant_identity`, `track_sid`, `track_name` |  |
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
| `service_call_failed` | error | `ros_service_caller` | `reason`, `service`, `interface_type`, `requester_identity`, `error` | `reason=start_failed`. Creating the service client, building the request or sending it failed for an accepted call; a client request can trigger it, for example an invalid service name or a body that does not fit the interface. |
| `service_call_rejected` | warn | `ros_service_caller` | `reason`, `service`, `interface_type`, `requester_identity`, `error`? | `reason` is `shutdown`, `missing_requester_identity`, `interface_type_resolution_failed` (carries `error`), or `requester_inflight_limit_reached`. |
| `service_calls_settled` | info / warn | `ros_service_caller` | `reason`, `count`, `requester_identity`? | Pending calls were failed in bulk. `reason=timeout` is logged at warn; `requester_disconnected` (with `requester_identity`) and `shutdown` at info. `count` is the number of calls. Not rate limited. |
| `service_response_dropped` | warn | `ros_service_caller` | `reason`, `service`, `interface_type`, `count` | A response arrived with no matching pending call (`reason=late_or_unknown_pending_call`). |
| `subscription_create_failed` | warn | `subscription_lease_manager` | `resource`, `kind`, `requester_identity`, `error` |  |
| `subscription_created` | info | `subscription_lease_manager` | `resource`, `kind`, `delivery`, `requester_identity` |  |
| `subscription_pruned` | info | `subscription_lease_manager` | `resource`, `kind`, `reason` | A subscription lost its last lease (`reason=lease_expired`). |
| `subscription_qos_resolved` | info | `data_track_publisher`, `ros_video_stream` | `resource`, `interface_type`, `publisher_count`, `source`, `reliability`, `durability`, `mixed_reliability`?, `mixed_durability`?, `override_id`? | A QoS other than the default was used, or publishers disagreed on reliability or durability. |
| `subscription_registry_shutdown_begin` | info | `subscription_lease_manager` | `subscription_count` |  |
| `subscription_renew_failed` | warn | `subscription_lease_manager` | `resource`, `kind`, `requester_identity`, `error` |  |
| `subscription_status_publish_failed` | warn | `subscription_lease_manager` | `requester_identity`, `session_id`, `error`, `count` |  |
| `topic_publish_request_failed` | error | `ros_topic_publisher` | `topic`, `requester_identity`, `interface_type`, `error` | Creating the publisher or publishing for an accepted request threw; a client request can trigger it. |
| `topic_publish_request_rejected` | warn | `ros_topic_publisher` | `reason`, `topic`, `requester_identity`, `max_topics`?, `interface_type`?, `error`?, `count` | `reason` is `invalid_request`, `forbidden`, or `publisher_cache_full` (with `max_topics`). |
| `topic_publisher_state_changed` | info | `ros_topic_publisher` | `reason`, `cached_publishers` | `reason=shutdown`; `cached_publishers` is the number of cached publishers. |
| `unsupported_heartbeat_kind` | warn | `subscription_lease_manager` | `kind`, `name`, `requester_identity`, `count` |  |
| `video_pipeline_callback_failed` | error | `gstreamer_video_pipeline` | `callback`, `error` |  |
| `video_stream_capture_failed` | warn | `video_track_publisher` | `stream_key`, `error` |  |
| `video_stream_frame_captured` | info | `video_track_publisher` | `stream_key`, `track_name`, `codec`?, `width`, `height`, `timestamp_us` | Logged once per published track. `codec` is present for passthrough streams. |
| `video_stream_input_codec_changed` | info | `ros_video_stream` | `stream_key`, `topic`, `previous_codec`, `codec` |  |
| `video_stream_input_layout_changed` | info | `ros_video_stream` | `stream_key`, `topic`, `previous_width`?, `width`?, `previous_height`?, `height`?, `previous_stride`?, `stride`?, `previous_format`?, `format`? | Each changed attribute adds `previous_<attribute>` and the new value. |
| `video_stream_passthrough_codec_changed` | warn | `video_track_publisher` | `stream_key`, `published_codec`, `source_codec`, `hint`, `count` | The frames are dropped; restart the bridge to publish the new codec. |
| `video_stream_passthrough_discontinuity` | warn | `video_track_publisher` | `stream_key`, `count` | Delta frames are discarded until the next key frame. |
| `video_stream_passthrough_feedback_failed` | warn | `video_track_publisher` | `stream_key`, `error`, `count` |  |
| `video_stream_passthrough_key_frame_stalled` | warn | `video_track_publisher` | `stream_key`, `waited_ms`, `timeout_ms` |  |
| `video_stream_passthrough_missing_parameter_sets` | warn | `video_track_publisher` | `stream_key`, `codec`, `hint` | Logged once per stream. |
| `video_stream_passthrough_over_budget` | warn | `video_track_publisher` | `stream_key`, `bitrate_bps`, `target_bitrate_bps` |  |
| `video_stream_passthrough_resumed` | info | `video_track_publisher` | `stream_key`, `discarded_frames`, `count` | `discarded_frames` were dropped while waiting for a key frame. |
| `video_stream_passthrough_send_failed` | warn | `video_track_publisher` | `stream_key`, `error`, `count` |  |
| `video_stream_passthrough_viewer_key_frame_request` | info | `video_track_publisher` | `stream_key`, `count` | `count` is the number of key frame requests made to the source, not of viewer requests. |
| `video_stream_passthrough_waiting_for_key_frame` | info | `video_track_publisher` | `stream_key`, `discarded_frames`, `count` | `discarded_frames` is the running total. |
| `video_stream_pipeline_recovery_disabled` | warn | `ros_video_stream` | `stream_key`, `reason`, `count` | The next image message starts a new pipeline. |
| `video_stream_pipeline_recovery_scheduled` | warn | `gstreamer_video_stream` | `stream_key`, `reason`, `restart_delay_ms`, `count`, `hint`?, `offered_caps`? | `hint` is added for caps mismatches and `offered_caps` when known. |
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

Events that carry a `count` field log at most once per window of about 5 s. The first occurrence
logs at once, and `count` is the number of occurrences since the previous line, including this one.
The exceptions are:

- `audio_stream_capture_failed_drop` and `audio_stream_publish_failed_retry` share one 1 s window
  per stream and have no `count`.
- `executor_pending_tasks_canceled` and `service_calls_settled` carry a `count` that is a number of
  tasks or calls, and are not rate limited.

Events without a `count` can still repeat when the underlying condition repeats, so do not assume a
line is rare because it is a warning.

## Stability

Event names and field keys are a contract for anyone who searches or alerts on them.

- Adding an event, a field, or a `reason` value is not breaking. Parsers should ignore events and
  fields they do not know.
- Renaming or removing an event, a field, or a `reason` value, or changing an event's level, is
  breaking. It is called out in the release notes with a migration note, like any breaking change.
- The text of `error` and `hint` can change and is not covered by this contract.
