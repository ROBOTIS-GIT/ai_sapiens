# Copyright 2026 ROBOTIS CO., LTD.
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, NotEqualsSubstitution


def declare_ankle_torque_guard():
    return DeclareLaunchArgument(
        'ankle_torque_guard',
        default_value=NotEqualsSubstitution(LaunchConfiguration('model'), 'k1_rev1'),
        choices=['true', 'false'],
        description='Apply angle-dependent ankle pitch limits. When disabled, rev2 and rev3 use motor maxima.',
    )


def safety_controller_parameters(model, guarded):
    if model == 'k1_rev1' and not guarded:
        return []
    config = Path(get_package_share_directory('ai_sapiens_safety_controller')) / 'config'
    profile = config / f'{model}.yaml'
    if profile.parent != config or not profile.is_file():
        raise RuntimeError(f'No ankle torque profile installed for model {model!r}')
    parameters = [str(profile)]
    if not guarded:
        parameters.append({
            'safety_controller.node_options_args': ['--ros-args', '-p', 'ankle_torque_guard:=false']
        })
    return parameters
