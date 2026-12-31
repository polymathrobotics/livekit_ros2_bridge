# Copyright 2025 Polymath Robotics, Inc.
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

"""Launch livekit_ros2_bridge_node alongside the external watchdog."""

# NOTE: Emitting Shutdown() on OnProcessExit causes `ros2 launch` to exit 0
# even when livekit_ros2_bridge_watchdog exits non-zero. Supervisors (systemd,
# containers) wrapping this launch file MUST use `Restart=always` (matching
# polymath-livekit-bridge.service); `Restart=on-failure` will not restart the
# service after a watchdog trip.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_setup(context):
    params_file = LaunchConfiguration('params_file').perform(context).strip()
    bridge_parameters = [params_file] if params_file else []

    bridge_node = Node(
        package='livekit_ros2_bridge',
        executable='livekit_ros2_bridge_node',
        name='livekit_ros2_bridge',
        output='screen',
        sigterm_timeout='3.0',
        sigkill_timeout='3.0',
        parameters=bridge_parameters,
    )

    watchdog_node = Node(
        package='livekit_ros2_bridge',
        executable='livekit_ros2_bridge_watchdog',
        name='livekit_ros2_bridge_watchdog',
        output='screen',
        parameters=[
            {
                'startup_grace_seconds': ParameterValue(
                    LaunchConfiguration('watchdog_startup_grace_seconds'),
                    value_type=float,
                ),
                'stale_timeout_seconds': ParameterValue(
                    LaunchConfiguration('watchdog_stale_timeout_seconds'),
                    value_type=float,
                ),
                'unhealthy_timeout_seconds': ParameterValue(
                    LaunchConfiguration('watchdog_unhealthy_timeout_seconds'),
                    value_type=float,
                ),
            }
        ],
    )

    return [
        bridge_node,
        watchdog_node,
        RegisterEventHandler(
            OnProcessExit(
                target_action=bridge_node,
                on_exit=[Shutdown(reason='livekit_ros2_bridge_node exited')],
            )
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=watchdog_node,
                on_exit=[Shutdown(reason='livekit_ros2_bridge_watchdog exited')],
            )
        ),
    ]


def generate_launch_description():
    """Build the Humble- and Jazzy-compatible launch description."""
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'params_file',
                default_value='',
                description='Path to the ROS 2 parameter YAML file for livekit_ros2_bridge_node.',
            ),
            DeclareLaunchArgument(
                'watchdog_startup_grace_seconds',
                default_value='30.0',
                description='Seconds to wait for the first bridge diagnostic after startup.',
            ),
            DeclareLaunchArgument(
                'watchdog_stale_timeout_seconds',
                default_value='15.0',
                description='Seconds without a bridge diagnostic before the watchdog exits.',
            ),
            DeclareLaunchArgument(
                'watchdog_unhealthy_timeout_seconds',
                default_value='15.0',
                description='Seconds an unhealthy bridge state may persist before exit.',
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
