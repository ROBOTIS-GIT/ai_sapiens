# Copyright 2026 ROBOTIS CO., LTD.
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest
import yaml


@pytest.mark.parametrize('model', ['k1_rev2', 'k1_rev3'])
def test_goal_torque_counts_match_lower_body_current_limits(model):
    config = Path(__file__).resolve().parents[1] / 'config' / f'{model}.yaml'
    profile = yaml.safe_load(config.read_text())['/**']['safety_controller']['ros__parameters']
    fixed = dict(zip(profile['fixed_motor_gpios'], profile['fixed_limits_nm'], strict=True))
    maxima = {**fixed, **dict.fromkeys(profile['motor_gpios'], profile['max_torque_nm'])}
    assert max(profile['yield_limits_nm']) <= profile['max_torque_nm']

    controls = Path(get_package_share_directory('ai_sapiens_description')) / 'ros2_control' / model
    counts = {}
    for side in ('left', 'right'):
        leg = ET.parse(controls / f'k1_{side}_leg.ros2_control.xacro')
        for motor in leg.findall(".//gpio[param='dxl']"):
            counts[motor.get('name')] = int(motor.findtext("param[@name='Current Limit']"))
    assert set(maxima) == set(counts)
    for motor, ceiling in maxima.items():
        # Goal Torque uses 0.01 N m/count. DHI truncates toward zero.
        assert int(ceiling / 0.01) == counts[motor]
        assert ceiling == pytest.approx(counts[motor] * 0.01, abs=1e-12, rel=0)
