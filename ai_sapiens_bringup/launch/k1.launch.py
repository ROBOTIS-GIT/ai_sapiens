#!/usr/bin/env python3
# Copyright 2026 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Author: Woojin Wie

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _control_cpu(value, mock):
    """Select a CPU for the controller manager update thread only."""
    if value == 'none':
        return None
    if value == 'auto':
        if mock:
            return None
        try:
            model = Path('/proc/device-tree/model').read_bytes()
            if model.startswith(b'NVIDIA Jetson Orin NX') and 2 in os.sched_getaffinity(0):
                return 2
        except (AttributeError, OSError):
            # Auto placement must not prevent startup on other hosts or restricted containers.
            return None
        return None
    try:
        allowed = os.sched_getaffinity(0)
    except (AttributeError, OSError) as exc:
        raise ValueError('control_cpu cannot verify the allowed CPU set') from exc
    if not value.isdecimal() or int(value) not in allowed:
        raise ValueError(f'control_cpu must be auto, none or an allowed CPU ID, got {value!r}')
    return int(value)


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument('start_rviz', default_value='false',
                              description='Whether to execute rviz2'),
        DeclareLaunchArgument('use_mock_hardware', default_value='false',
                              description='Use mock hardware mirroring command.'),
        DeclareLaunchArgument('mock_sensor_commands', default_value='false',
                              description='Enable mock sensor commands.'),
        DeclareLaunchArgument('model', default_value='k1_rev3',
                              choices=['k1_rev1', 'k1_rev2', 'k1_rev3'],
                              description='Model name.'),
        DeclareLaunchArgument(
            'control_cpu', default_value='auto',
            description='1 kHz loop CPU. auto selects CPU 2 on physical Orin NX, '
                        'none keeps the inherited affinity, or choose an allowed CPU ID.'),
        DeclareLaunchArgument('ankle_torque_guard', default_value='true',
                              choices=['true', 'false'],
                              description='Apply angle-dependent ankle pitch torque limits.'),
    ]

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])


def launch_setup(context):
    guarded = LaunchConfiguration('ankle_torque_guard').perform(context) == 'true'

    start_rviz = LaunchConfiguration('start_rviz')
    use_mock_hardware = LaunchConfiguration('use_mock_hardware')
    mock_sensor_commands = LaunchConfiguration('mock_sensor_commands')
    model = LaunchConfiguration('model')
    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]),
        ' ',
        PathJoinSubstitution([FindPackageShare('ai_sapiens_description'),
                              'urdf',
                              model,
                              'k1.urdf.xacro']),
        ' ',
        'use_mock_hardware:=', use_mock_hardware,
        ' ',
        'mock_sensor_commands:=', mock_sensor_commands,
        ' ',
        'model:=', model,
    ])

    controller_manager_config = PathJoinSubstitution([
        FindPackageShare('ai_sapiens_bringup'), 'config',
        'k1_rev1', 'k1_rev1_controllers.yaml'
    ])
    rviz_config_file = PathJoinSubstitution([
        FindPackageShare('ai_sapiens_description'), 'rviz', 'k1.rviz'
    ])

    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str)
    }

    safety_profile = PathJoinSubstitution([
        FindPackageShare('ai_sapiens_safety_controller'), 'config',
        f'{model.perform(context)}.yaml',
    ])
    manager_parameters = [robot_description, controller_manager_config, safety_profile]
    control_cpu = _control_cpu(
        LaunchConfiguration('control_cpu').perform(context),
        IfCondition(use_mock_hardware).evaluate(context))
    if control_cpu is not None:
        manager_parameters.append({'cpu_affinity': control_cpu})
    if not guarded:
        manager_parameters.append({
            'safety_controller.node_options_args': [
                '--ros-args', '-p', 'ankle_torque_guard:=false',
            ],
        })

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=manager_parameters,
        output='both',
    )

    robot_state_pub_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[robot_description],
        output='screen'
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen',
        condition=IfCondition(start_rviz)
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            'imu_sensor_broadcaster',
        ],
        output='screen'
    )

    rc_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['rc_broadcaster'],
        output='screen'
    )

    joint_group_impedance_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_group_impedance_controller', 'safety_controller', '--activate-as-group'],
        output='screen'
    )

    delay_rviz_after_joint_state_broadcaster_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[rviz_node]
        )
    )

    return [
        control_node, robot_state_pub_node, joint_state_broadcaster_spawner,
        rc_broadcaster_spawner, joint_group_impedance_controller_spawner,
        delay_rviz_after_joint_state_broadcaster_spawner,
    ]
