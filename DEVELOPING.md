# Developing

`livekit_ros2_bridge` is a standard ROS 2 package. After sourcing the target ROS 2 environment and
workspace, use normal `colcon` commands from the workspace root:

```bash
colcon build --packages-up-to livekit_ros2_bridge
colcon test --packages-select livekit_ros2_bridge
colcon test-result --verbose
```

The build infers the LiveKit SDK artifact from `ROS_DISTRO` when `LIVEKIT_SDK_DISTRO` is unset, so
make sure the sourced environment matches the distro you intend to build.

## Formatting and linting

Formatting and linting come from the shared
[Polymath code standard](https://github.com/polymathrobotics/polymath_code_standard) pre-commit
hooks, which bundle their own clang-format, cpplint, cmakelint, yamlfix, and pymarkdown settings.
Install [pre-commit](https://pre-commit.com), for example with
[uv](https://github.com/astral-sh/uv), then enable the hooks in your clone:

```bash
uv tool install --with pre-commit-uv pre-commit
pre-commit install
```

To check the whole tree rather than only staged files, run `pre-commit run --all-files`.

## Pull requests

In the PR description:

- describe what changes for users of the bridge
- say clearly if the change is breaking (see [Releasing](#releasing))

Don't change the version in `package.xml`; that happens in release PRs.

## Logging

Log through `LogEvent` (`src/utils/log_event.hpp`), not raw `RCLCPP_*` calls. A line is
`event=<snake_case_name>` followed by `key=value` fields.

- Free text such as errors and hints goes through `fieldQuoted` or `fieldOrQuoted`. Other strings
  are quoted automatically when they need it; the header comment explains the rule.
- Levels are a rule of thumb: `error` for a failure the bridge can't continue past, `warn` for a
  refused request or a degraded state it recovers from, `info` for lifecycle and state changes, and
  `debug` for diagnostic detail.
- Events that can repeat use an `EventThrottle`: log only when `record()` returns non-zero, and add
  that value as `count`.
- If you rename or remove an event or field, update any docs that name it, and say so in the PR
  description so it goes under Changed in the release notes.

## Releasing

The bridge follows [semantic versioning](https://semver.org). A release is a `vX.Y.Z` tag on
`main` with a GitHub release.

A change is breaking when it can stop a deployed client or parameter file from working. That
includes:

- a protocol change that existing clients can't handle, such as a renamed or removed RPC, field,
  or data-packet topic
- a renamed or removed ROS parameter, or a changed default
- a renamed or removed track, or a change to what the bridge publishes on ROS topics such as
  `/diagnostics`
- dropping a supported ROS distro

Before 1.0.0, breaking changes and new features bump the minor version, and fixes bump the patch
version.

1. Open a PR that sets the new version in `package.xml`.
2. Once it merges, draft a GitHub release with tag `vX.Y.Z` targeting the commit the PR landed as,
   and generate its notes.
3. Above the generated PR list, write the user-facing changes under Breaking, Added, Changed, and
   Fixed, leaving out empty headings, with a migration note for each breaking change. Then publish;
   publishing creates the tag.
