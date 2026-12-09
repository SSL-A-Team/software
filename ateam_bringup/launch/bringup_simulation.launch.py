# Copyright 2021 A Team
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

from ateam_bringup.actions import (
    ChangeGameControllerConfig,
    ChangeGameControllerTeamName
)
from ateam_bringup.substitutions import (
    InterfaceFromAddressSubstitution,
    PackageLaunchFileSubstitution
)
from ateam_bringup.utils import remap_indexed_topics

import launch
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription
)
from launch.conditions import IfCondition
from launch.launch_description_sources import FrontendLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():
    return launch.LaunchDescription([
        DeclareLaunchArgument('start_sim', default_value='True'),
        DeclareLaunchArgument('start_gc', default_value='True'),
        DeclareLaunchArgument('start_ui', default_value='True'),
        DeclareLaunchArgument('start_kenobi', default_value='True'),
        DeclareLaunchArgument('headless_sim', default_value='True'),
        DeclareLaunchArgument('sim_ip', default_value='127.0.0.1'),
        DeclareLaunchArgument('gc_ip', default_value='172.17.0.2'),
        DeclareLaunchArgument('team_name', default_value='A-Team'),
        DeclareLaunchArgument('blue_team', default_value='A-Team'),
        DeclareLaunchArgument('yellow_team', default_value='RoboJackets'),

        IncludeLaunchDescription(
            FrontendLaunchDescriptionSource(
                PackageLaunchFileSubstitution('ateam_bringup',
                                              'yass_sim.launch.xml')),
            condition=IfCondition(LaunchConfiguration('start_sim'))
        ),

        GroupAction(
            actions=[
                IncludeLaunchDescription(
                    FrontendLaunchDescriptionSource(
                        PackageLaunchFileSubstitution('ateam_bringup',
                                                      'ssl_game_controller.launch.xml'))
                ),
                ChangeGameControllerConfig(gc_address='172.17.0.2', configs={
                    'autoContinue': False
                }),
                ChangeGameControllerTeamName(
                    gc_address='172.17.0.2', color='blue',
                    name=LaunchConfiguration('blue_team')),
                ChangeGameControllerTeamName(
                    gc_address='172.17.0.2', color='yellow',
                    name=LaunchConfiguration('yellow_team')),

            ],
            condition=IfCondition(LaunchConfiguration('start_gc'))
        ),

        IncludeLaunchDescription(
            FrontendLaunchDescriptionSource(
                PackageLaunchFileSubstitution('ateam_bringup',
                                              'league_bridges.launch.xml')),
            launch_arguments={
                'gc_net_interface_address':
                    InterfaceFromAddressSubstitution(
                        LaunchConfiguration('gc_ip')),
                'gc_ip_address': LaunchConfiguration('gc_ip'),
                'vision_net_interface_address':
                    InterfaceFromAddressSubstitution(
                        LaunchConfiguration('sim_ip')),
                'vision_port': '10020',
                'team_name': LaunchConfiguration('team_name')
            }.items()
        ),

        IncludeLaunchDescription(
            FrontendLaunchDescriptionSource(
                PackageLaunchFileSubstitution('ateam_bringup',
                                              'ui.launch.xml')),
            condition=IfCondition(LaunchConfiguration('start_ui'))
        ),

        IncludeLaunchDescription(
            FrontendLaunchDescriptionSource(
                PackageLaunchFileSubstitution('ateam_joystick_control',
                                              'joystick_controller.launch.xml')
            )
        ),

        Node(
            package='ateam_radio_bridge',
            executable='radio_bridge_node',
            name='radio_bridge',
            parameters=[{
                'net_interface_address': '127.0.0.1',
                'use_hello_source_port': True,
                'gc_team_name': LaunchConfiguration('team_name')
            }],
            respawn=True,
            remappings=remap_indexed_topics([
                ('~/robot_motion_commands/robot', '/robot_motion_commands/robot'),
                ('~/robot_feedback/basic/robot', '/robot_feedback/basic/robot'),
                ('~/robot_feedback/extended/robot',
                 '/robot_feedback/extended/robot'),
                ('~/robot_feedback/connection/robot',
                 '/robot_feedback/connection/robot'),
                ('~/robot_feedback/error/robot', '/robot_feedback/error/robot'),
            ]),
        ),

        IncludeLaunchDescription(
            FrontendLaunchDescriptionSource(
                PackageLaunchFileSubstitution('ateam_bringup',
                                              'state_tracking.launch.xml')
            ),
            launch_arguments={
                'team_name': LaunchConfiguration('team_name'),
            }.items()
        ),

        IncludeLaunchDescription(
            FrontendLaunchDescriptionSource(
                PackageLaunchFileSubstitution(
                    'ateam_bringup', 'kenobi.launch.xml'
                )
            ),
            condition=IfCondition(LaunchConfiguration('start_kenobi'))
        ),

        Node(
            package='ssl_ros_bridge',
            executable='sim_control_bridge_node',
            name='sim_control_bridge',
            respawn=True,
        ),
    ])
