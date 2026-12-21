# Copyright 2026 A Team
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

"""One robot on the bench over USB, through the radio bridge.

The robot runs a bench test image (e.g. bench-wheel-torque) on its control
board, connected by USB. Its telemetry publishes on the same topics as over
radio, so existing layouts, converters and bags work, plus
/robot_feedback/bench/robotN and /robot_link_status/robotN. The firmware
parameter services (/get_firmware_param, /set_firmware_param) reach it.

  ros2 launch ateam_bringup bench_usb.launch.py
  ros2 launch ateam_bringup bench_usb.launch.py usb_port:=/dev/ttyACM0 usb_robot_id:=3

The robot id comes from the board's ID switch unless usb_robot_id overrides it.
With tuning:=true (default) the wheel current loop tuning node runs too, and
with foxglove:=true (default) foxglove_bridge serves it all to Lichtblick on
ws://localhost:8765. Clients of the bridge can call services, including the
tuning node's start_sweep, which drives the motors, so it listens on
localhost only; foxglove_address:=0.0.0.0 opens it to the network.
"""

from ateam_bringup.utils import remap_indexed_topics

import launch
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():
    return launch.LaunchDescription([
        DeclareLaunchArgument('usb_port', default_value='/dev/ateam_bench'),
        DeclareLaunchArgument('usb_robot_id', default_value='-1'),
        DeclareLaunchArgument('tuning', default_value='true'),
        DeclareLaunchArgument('foxglove', default_value='true'),
        DeclareLaunchArgument('foxglove_port', default_value='8765'),
        DeclareLaunchArgument('foxglove_address', default_value='127.0.0.1'),

        Node(
            package='ateam_radio_bridge',
            executable='radio_bridge_node',
            name='radio_bridge',
            parameters=[{
                'usb_port': LaunchConfiguration('usb_port'),
                'usb_robot_id': LaunchConfiguration('usb_robot_id'),
            }],
            remappings=remap_indexed_topics([
                ('~/robot_motion_commands/robot', '/robot_motion_commands/robot'),
                ('~/robot_feedback/basic/robot', '/robot_feedback/basic/robot'),
                ('~/robot_feedback/extended/robot', '/robot_feedback/extended/robot'),
                ('~/robot_feedback/bench/robot', '/robot_feedback/bench/robot'),
                ('~/robot_feedback/connection/robot', '/robot_feedback/connection/robot'),
                ('~/robot_feedback/error/robot', '/robot_feedback/error/robot'),
                ('~/robot_link_status/robot', '/robot_link_status/robot'),
            ]),
        ),

        Node(
            package='ateam_calibration',
            executable='wheel_tuning_node',
            name='wheel_tuning',
            condition=IfCondition(LaunchConfiguration('tuning')),
        ),

        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            parameters=[{
                'port': LaunchConfiguration('foxglove_port'),
                'address': LaunchConfiguration('foxglove_address'),
                # the 1 kHz extended telemetry is large; keep a deeper send buffer
                'send_buffer_limit': 100000000,
            }],
            condition=IfCondition(LaunchConfiguration('foxglove')),
        ),
    ])
