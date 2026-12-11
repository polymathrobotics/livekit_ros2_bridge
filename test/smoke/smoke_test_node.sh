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
# Usage: smoke_test_node.sh COMMAND [ARGS...]
# Fails unless COMMAND is still running after RUN_TIME_S seconds, then exits 0
# within SHUTDOWN_TIMEOUT_S seconds of a SIGINT to its process group.
# A command that ignores SIGINT gets SIGABRT, so it leaves a core and stack dump.
set -uo pipefail
set -m  # run COMMAND in its own process group, with SIGINT not ignored

readonly RUN_TIME_S=3
readonly SHUTDOWN_TIMEOUT_S=10

"$@" &
readonly pid=$!

sleep "${RUN_TIME_S}"
if ! kill -0 "${pid}" 2>/dev/null; then
  wait "${pid}"
  echo "[FAIL] node exited during startup with code $?"
  exit 1
fi

kill -INT -- "-${pid}"
deadline=$((SECONDS + SHUTDOWN_TIMEOUT_S))
while kill -0 "${pid}" 2>/dev/null && ((SECONDS < deadline)); do
  sleep 0.1
done

if kill -0 "${pid}" 2>/dev/null; then
  echo "[FAIL] node still running ${SHUTDOWN_TIMEOUT_S}s after SIGINT, sending SIGABRT"
  kill -ABRT -- "-${pid}"
  sleep 2
  kill -KILL -- "-${pid}" 2>/dev/null
  exit 1
fi

wait "${pid}"
exit_code=$?
if ((0 != exit_code)); then
  echo "[FAIL] node exited with code ${exit_code} after SIGINT"
  exit "${exit_code}"
fi
echo "[PASS] node started and shut down cleanly"
