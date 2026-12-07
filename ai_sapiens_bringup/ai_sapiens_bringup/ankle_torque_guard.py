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
        description='Apply the ankle torque profile (enabled by default for K1 rev2 and rev3).',
    )


def controller_profile(model):
    config = Path(get_package_share_directory('ai_sapiens_ankle_torque_controller')) / 'config'
    profile = config / f'{model}.yaml'
    if profile.parent != config or not profile.is_file():
        raise RuntimeError(f'No ankle torque profile installed for model {model!r}')
    return str(profile)
