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

"""Check the K1 update thread placement without starting a control node."""

from pathlib import Path
from runpy import run_path
from unittest.mock import patch

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
import pytest


K1 = run_path(str(Path(__file__).resolve().parents[1] / 'launch/k1.launch.py'))


def manager_parameters(**overrides):
    """Resolve the launch configuration without executing any node actions."""
    context = LaunchContext()
    for action in K1['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    context.launch_configurations.update(overrides)
    setup = K1['launch_setup']
    parameters = []

    def node(*args, **kwargs):
        if kwargs['executable'] == 'ros2_control_node':
            parameters.extend(kwargs['parameters'])
        return Node(*args, **kwargs)

    with patch.dict(setup.__globals__, Node=node):
        setup(context)
    assert parameters
    return {k: v for entry in parameters if isinstance(entry, dict) for k, v in entry.items()}


@patch('os.sched_getaffinity', return_value={0, 2, 7}, create=True)
@patch.object(Path, 'read_bytes', return_value=b'NVIDIA Jetson Orin NX 16GB\0')
def test_k1_update_thread(model, affinity):
    """Restrict automatic placement to allowed cores on physical K1 systems."""
    assert manager_parameters()['cpu_affinity'] == 2
    assert 'cpu_affinity' not in manager_parameters(use_mock_hardware='true')
    assert 'cpu_affinity' not in manager_parameters(control_cpu='none')
    assert manager_parameters(control_cpu='0')['cpu_affinity'] == 0
    assert manager_parameters(control_cpu='7')['cpu_affinity'] == 7
    affinity.return_value = {1}
    assert 'cpu_affinity' not in manager_parameters()


@patch('os.sched_getaffinity', return_value={0, 2}, create=True)
@patch.object(Path, 'read_bytes', return_value=b'Other board')
def test_leave_other_platforms_alone(model, affinity):
    """Preserve the default scheduler on hosts without a matching model."""
    assert 'cpu_affinity' not in manager_parameters()
    model.side_effect = FileNotFoundError()
    assert 'cpu_affinity' not in manager_parameters()
    affinity.assert_not_called()


@patch('os.sched_getaffinity', side_effect=PermissionError, create=True)
@patch.object(Path, 'read_bytes', return_value=b'NVIDIA Jetson Orin NX 16GB\0')
def test_inaccessible_affinity(model, affinity):
    """Auto tolerates an inaccessible CPU mask while explicit IDs must be verified."""
    assert 'cpu_affinity' not in manager_parameters()
    with pytest.raises(ValueError, match='control_cpu'):
        manager_parameters(control_cpu='2')


@pytest.mark.parametrize('value', ['3', '1-3', '-1', '0,2', ''])
def test_invalid_or_excluded_core(value):
    """Reject invalid or unavailable explicit CPU selections."""
    with patch('os.sched_getaffinity', return_value={0, 2}, create=True):
        with pytest.raises(ValueError, match='control_cpu'):
            manager_parameters(control_cpu=value)
