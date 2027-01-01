#!/usr/bin/env bash
# Copyright 2026 Polymath Robotics, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Smoke test for the external watchdog executable and its launch file:
# 1. livekit_ros2_bridge_watchdog accepts integer CLI parameter overrides and
#    exits non-zero when no matching /diagnostics message arrives.
# 2. livekit_ros2_bridge_watchdog rejects invalid CLI parameters cleanly.
# 3. livekit_ros2_bridge_with_watchdog.launch.py parses via `ros2 launch --show-args`.
# 4. Running `ros2 launch` exercises _launch_setup, ParameterValue float
#    conversion, and OnProcessExit Shutdown() end-to-end.
set -uo pipefail

watchdog_output=$(timeout -k 3 10 ros2 run livekit_ros2_bridge livekit_ros2_bridge_watchdog \
  --ros-args \
  -p target_status_name:=smoke_test_watchdog_connection \
  -p startup_grace_seconds:=1 \
  -p stale_timeout_seconds:=1 \
  -p unhealthy_timeout_seconds:=1 2>&1)
watchdog_exit=$?

if ((watchdog_exit == 124)); then
  echo "[FAIL] watchdog timed out waiting to trip"
  echo "${watchdog_output}"
  exit 1
fi
if ((watchdog_exit != 1)); then
  echo "[FAIL] watchdog exited ${watchdog_exit} (expected 1) with no matching diagnostics"
  echo "${watchdog_output}"
  exit 1
fi
if [[ "${watchdog_output}" != *"event=bridge_watchdog_trip"* ]]; then
  echo "[FAIL] watchdog exited ${watchdog_exit} without event=bridge_watchdog_trip"
  echo "${watchdog_output}"
  exit 1
fi
if [[ "${watchdog_output}" != *"reason=diagnostics_startup_timeout"* ]]; then
  echo "[FAIL] watchdog exited ${watchdog_exit} without reason=diagnostics_startup_timeout"
  echo "${watchdog_output}"
  exit 1
fi

invalid_output=$(timeout -k 3 10 ros2 run livekit_ros2_bridge livekit_ros2_bridge_watchdog \
  --ros-args \
  -p startup_grace_seconds:=0 2>&1)
invalid_exit=$?

if ((invalid_exit == 124)); then
  echo "[FAIL] watchdog timed out on invalid CLI parameter"
  echo "${invalid_output}"
  exit 1
fi
if ((invalid_exit != 1)); then
  echo "[FAIL] watchdog exited ${invalid_exit} (expected 1) on invalid CLI parameter"
  echo "${invalid_output}"
  exit 1
fi
if [[ "${invalid_output}" != *"event=bridge_watchdog_config_invalid"* ]]; then
  echo "[FAIL] watchdog exited ${invalid_exit} without event=bridge_watchdog_config_invalid"
  echo "${invalid_output}"
  exit 1
fi

launch_args_output=$(ros2 launch --show-args livekit_ros2_bridge livekit_ros2_bridge_with_watchdog.launch.py 2>&1)
launch_args_exit=$?
if ((launch_args_exit != 0)); then
  echo "[FAIL] ros2 launch --show-args failed with code ${launch_args_exit}"
  echo "${launch_args_output}"
  exit 1
fi
for arg in params_file watchdog_startup_grace_seconds watchdog_stale_timeout_seconds watchdog_unhealthy_timeout_seconds; do
  if [[ "${launch_args_output}" != *"'${arg}'"* ]]; then
    echo "[FAIL] launch file missing expected argument '${arg}'"
    echo "${launch_args_output}"
    exit 1
  fi
done

launch_output=$(timeout -k 3 15 env -u LIVEKIT_TOKEN \
  ros2 launch livekit_ros2_bridge livekit_ros2_bridge_with_watchdog.launch.py \
  watchdog_startup_grace_seconds:=5 \
  watchdog_stale_timeout_seconds:=5 \
  watchdog_unhealthy_timeout_seconds:=5 2>&1)
launch_exit=$?

if ((launch_exit == 124)); then
  echo "[FAIL] ros2 launch timed out waiting for OnProcessExit shutdown"
  echo "${launch_output}"
  exit 1
fi
if ((launch_exit != 0)); then
  echo "[FAIL] ros2 launch exited ${launch_exit} (expected 0 on OnProcessExit Shutdown)"
  echo "${launch_output}"
  exit 1
fi
if [[ "${launch_output}" != *"process[livekit_ros2_bridge_node-"*"was required: shutting down launched system"* ]]; then
  echo "[FAIL] ros2 launch exited 0 without expected OnProcessExit shutdown"
  echo "${launch_output}"
  exit 1
fi
if ! grep -Eq 'livekit_ros2_bridge_watchdog-.*process started with pid' <<< "${launch_output}"; then
  echo "[FAIL] ros2 launch exited 0 without watchdog starting"
  echo "${launch_output}"
  exit 1
fi
if [[ "${launch_output}" == *"event=bridge_watchdog_config_invalid"* ]]; then
  echo "[FAIL] ros2 launch logged unexpected event=bridge_watchdog_config_invalid"
  echo "${launch_output}"
  exit 1
fi
if [[ "${launch_output}" == *"event=bridge_watchdog_trip"* ]]; then
  echo "[FAIL] ros2 launch logged unexpected event=bridge_watchdog_trip"
  echo "${launch_output}"
  exit 1
fi
if ! grep -Eq 'livekit_ros2_bridge_watchdog-.*(process has finished cleanly|exit code -2([^0-9]|$))' <<< "${launch_output}"; then
  echo "[FAIL] ros2 launch exited 0 without watchdog stopping cleanly or via early SIGINT"
  echo "${launch_output}"
  exit 1
fi

echo "[PASS] watchdog CLI checks and end-to-end launch shutdown passed"
