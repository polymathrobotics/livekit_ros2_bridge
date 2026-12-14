# Logging

This document describes the log lines `livekit_ros2_bridge` writes: their format, what the levels
mean, and the events you are most likely to alert on. It is written for people who read the logs,
search them, or build alerts on them. The bridge emits more events than the ones listed here; find
them by searching `src/` for `LogEvent(`.

## Line format

The bridge logs through the ROS logging system, which adds its own prefix. With the default console
format a line looks like this:

```text
[WARN] [1767312000.123456789] [livekit_ros2_bridge.rpc_router]: event=rpc_request_rejected method=ros2.service.call request_id=7f3c2a requester_identity=operator-1 reason=forbidden service=/restricted/srv
```

After the ROS prefix, the message starts with `event=<name>` and is followed by space-separated
`key=value` fields. Event names and field keys are `snake_case`. The prefix depends on your ROS
logging configuration, for example `RCUTILS_CONSOLE_OUTPUT_FORMAT`, so look fields up by key, not by
position. Numbers are written as is, booleans as `true` and `false`, and enum values by name, such
as `state=Reconnecting`.

Lines from different threads are not ordered by cause. Log lines can contain client-supplied
strings, identities and URLs, so keep that in mind before sharing logs.

## Values

Free text such as `error`, `hint` and `offered_caps` is always written in double quotes. Other
string values, such as identities, topic and service names, request ids, session ids and URLs, are
written bare unless they contain a space, quote, backslash, `=` or control character, in which case
they are quoted too. A value a client chose therefore cannot split a line or fake a field. A few
keys, such as `track_name`, are quoted on some events and bare on others, so a parser must accept
both forms for every key.

Inside quotes, `\"` and `\\` stand for a quote and a backslash, and `\n`, `\r` and `\t` for newline,
carriage return and tab. Every other byte below 0x20, and DEL (0x7f), is written as `\xNN` with two
lowercase hex digits, such as `\x1b`. Bytes of 0x80 and above, which is non-ASCII UTF-8, pass through
unchanged, so a consumer that treats Unicode separators such as U+2028 as line breaks could still
see one line as two.

A placeholder is written bare in place of a missing value: `<unknown>` for a missing or empty value,
`<absent>` for a `session_id` or heartbeat `name` the client did not send, `<null>` for a null string
pointer, and `unknown_exception` for an `error` when there was no standard exception.

A tokenizer for a line, after the ROS prefix, that handles both forms:

```python
import re

FIELD = re.compile(r'([a-z0-9_]+)=("(?:[^"\\]|\\.)*"|\S*)')
```

The regex returns raw tokens. For a quoted token, drop the surrounding quotes and decode the escapes
above. Ignore lines that do not contain `event=`, since other components can write to the same
console stream.

## Loggers and levels

Every component logger is named `livekit_ros2_bridge.<component>`, such as
`livekit_ros2_bridge.rpc_router`. The node has its own logger, `livekit_ros2_bridge` (with the
namespace prefix when the node runs in a namespace). Component loggers are children of the name
`livekit_ros2_bridge`, so setting a level on it changes all of them, while setting it on one
component changes only that component:

```bash
ros2 run livekit_ros2_bridge livekit_ros2_bridge_node --ros-args \
  --log-level livekit_ros2_bridge.rpc_router:=debug
```

| Level | Meaning in this bridge |
| --- | --- |
| `error` | The bridge could not do something it needs, such as start, handle a request it accepted, or keep a component running |
| `warn` | A request or packet the bridge refused, or something degraded that the bridge recovers from |
| `info` | Lifecycle and state changes, and notices about streaming |
| `debug` | Detail that is only useful when diagnosing a problem |

The level says how the bridge handled an event, not who caused it. A client that sends bad requests
produces `warn` lines, and a client request or a remote service can also cause `error` lines, so an
`error` line does not by itself mean a fault in the bridge. Alert on the event name and level, not
on whether a line has an `error=` field.

One failure can log more than one line. A service call that fails to start logs
`service_call_failed` and then `rpc_request_failed`, and a client that hits the per-requester call
limit logs a warn `service_call_rejected` and then an error `rpc_request_failed`. A configuration
failure logs `node_config_load_failed` and then `node_startup_failed`. Count events with this in
mind.

## Key events

| Event | Level | Fields | Notes |
| --- | --- | --- | --- |
| `node_startup` | info | `version`, `protocol_version` |  |
| `node_startup_failed` | error | `error` | The node does not start. |
| `node_config_load_failed` | error | `stage`, `error` | `stage` names the configuration step that failed. The node does not start; this is followed by `node_startup_failed`. |
| `connection_state_changed` | info | `state` | `state` is `Connected`, `Reconnecting`, or `Disconnected`. |
| `room_disconnected` | warn | `disconnect_reason` | `disconnect_reason` is the SDK's reason name. |
| `room_connect_failed` | error | `reason`, `url`, `token_present`, `error`? | `reason` is `connect_returned_false`, `exception` (with `error`), or `local_participant_unavailable`. |
| `connection_watchdog_unhealthy` | info / warn | `reason`?, `connection_state`?, `recovery_timeout_seconds` | Info with `reason=startup_connect_pending` at startup, warn with `connection_state` when the connection leaves `Connected`. At most one per outage. |
| `connection_watchdog_recovered` | info | `unhealthy_duration_seconds` |  |
| `connection_watchdog_shutdown` | error | `shutdown_reason`, `recovery_timeout_seconds` | The process exits with a failure status shortly after this line, so later lines may be lost. |
| `rpc_request_rejected` | warn | `method`, `request_id`, `requester_identity`, `reason`, `request_field`?, `service`?, `resource`?, `error`? | `reason` is `unauthorized`, `forbidden` (access policy), or `invalid_request` (validation). |
| `rpc_request_failed` | error | `method`, `request_id`, `requester_identity`, `service`?, `error` | A handler failed for a reason other than request validation. A client request or a remote service call, for example one that timed out, can trigger it. |
| `service_call_rejected` | warn | `reason`, `service`, `interface_type`, `requester_identity`, `error`? | `reason` is `shutdown`, `missing_requester_identity`, `interface_type_resolution_failed`, or `requester_inflight_limit_reached`. |
| `service_call_failed` | error | `reason`, `service`, `interface_type`, `requester_identity`, `error` | `reason=start_failed`. Creating the client, building the request or sending it failed for an accepted call. |
| `topic_publish_request_rejected` | warn | `reason`, `topic`, `requester_identity`, `max_topics`?, `interface_type`?, `error`?, `count` | `reason` is `invalid_request`, `forbidden`, or `publisher_cache_full`. |

The connection watchdog events appear only when the watchdog is enabled, which it is by default
(`health.watchdog.enabled`, see [configuration](./configuration.md)). A key ending in `?` is not on
every line of the event. `count` is explained below.

## Rate limiting

Warnings that can repeat quickly are throttled per call site. The first occurrence logs at once.
After that the site logs at most once per window, about 5 s, and `count` is the number of
occurrences at that site since its previous line, including this one. A burst that ends inside a
window is never reported, so the sum of `count` values is a lower bound and you should not alert on
exact counts. Events without a `count` can repeat as fast as the underlying condition does, up to
frame rate, so alert on a rate rather than on a single occurrence.

## Stability

Event names and field keys are a contract for operators and for tools that read the bridge's logs.
Renaming or removing one is a breaking change, called out in the release notes with a migration
note. This is not part of the LiveKit protocol: [`protocol.md`](./protocol.md) treats logging as an
operational concern that protocol clients must not rely on.

Everything else, including free-text values, `reason` and other enumerated values, levels, logger
names, rate-limit windows and the exact meaning of `count`, can change in any release. Adding an
event, field or value is not breaking, so parsers should ignore ones they do not know.
