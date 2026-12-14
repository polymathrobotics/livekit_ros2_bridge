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

If the change adds, renames or removes a log event or field, or changes an event's level or an
enumerated value, update [docs/logging.md](docs/logging.md) in the same PR.

Don't change the version in `package.xml`; that happens in release PRs.

## Releasing

The bridge follows [semantic versioning](https://semver.org). A release is a `vX.Y.Z` tag on
`main` with a GitHub release.

A change is breaking when it can stop a deployed client, parameter file, or log consumer such as an
alert, dashboard or parser from working. That includes:

- a protocol change that existing clients can't handle, such as a renamed or removed RPC, field,
  or data-packet topic
- a renamed or removed ROS parameter, or a changed default
- a renamed or removed track, or a change to what the bridge publishes on ROS topics such as
  `/diagnostics`
- a renamed or removed log event or field, a renamed or removed value of an enumerated field such
  as `reason`, or a changed level for an event, as documented in `docs/logging.md` (see
  [Stability](docs/logging.md#stability) for what is covered)
- dropping a supported ROS distro

Before 1.0.0, breaking changes and new features bump the minor version, and fixes bump the patch
version.

1. Open a PR that sets the new version in `package.xml`.
2. Once it merges, draft a GitHub release with tag `vX.Y.Z` targeting the commit the PR landed as,
   and generate its notes.
3. Above the generated PR list, write the user-facing changes under Breaking, Added, Changed, and
   Fixed, leaving out empty headings, with a migration note for each breaking change. Then publish;
   publishing creates the tag.
