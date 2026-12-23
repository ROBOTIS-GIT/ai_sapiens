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

"""Check the K1 rev3 description used by ROS and MuJoCo."""

import math
from pathlib import Path
import shutil
from unittest.mock import patch
import xml.etree.ElementTree as ET

import pytest
import xacro
import xacro.substitution_args


PACKAGE = Path(__file__).resolve().parents[1]
URDF = PACKAGE / 'urdf/k1_rev3/k1.urdf'
SIM = PACKAGE / 'mujoco/k1_rev3'


def test_joint_contract_and_assets():
    """Keep the policy joint naming and resolve each revision-specific mesh."""
    robot = ET.parse(URDF).getroot()
    previous = ET.parse(PACKAGE / 'urdf/k1_rev2/k1.urdf').getroot()
    joints = {j.get('name'): j for j in robot.findall('joint')}
    assert robot.get('name') == 'k1_rev3'
    assert len(robot.findall('link')) == 25
    assert sum(j.get('type') == 'revolute' for j in joints.values()) == 23
    assert not robot.findall('.//mimic')
    assert set(joints) == {j.get('name') for j in previous.findall('joint')}
    for old in previous.findall('joint'):
        joint = joints[old.get('name')]
        assert joint.get('type') == old.get('type')
        for tag in ('parent', 'child', 'axis'):
            if old.find(tag) is not None:
                assert joint.find(tag).attrib == old.find(tag).attrib
    for side in ('left', 'right'):
        shoulder = joints[f'{side}_shoulder_yaw_joint'].find('origin')
        wrist = joints[f'{side}_wrist_roll_joint'].find('origin')
        assert float(shoulder.get('xyz').split()[2]) == pytest.approx(-0.0697, abs=1e-7)
        assert float(wrist.get('xyz').split()[0]) == pytest.approx(0.0697, abs=1e-7)
    for mesh in robot.findall('.//geometry/mesh'):
        filename = mesh.get('filename')
        assert filename.startswith('package://ai_sapiens_description/meshes/k1_rev3/')
        assert (PACKAGE / filename.split('ai_sapiens_description/', 1)[1]).is_file()


@pytest.mark.parametrize('options, scene', [
    ({'use_mock_hardware': 'true'}, None),
    ({'sim_mujoco': 'true', 'mujoco_gantry': 'false'}, 'scene.xml'),
    ({'sim_mujoco': 'true', 'mujoco_gantry': 'true'}, 'scene_gantry.xml'),
    ({'sim_mujoco': 'true', 'radiomaster_usb': 'true'}, 'scene_gantry.xml'),
])
def test_runtime_entry_point(options, scene, tmp_path):
    """Expand the launch Xacro with only rev3 descriptions and controls installed."""
    package = tmp_path / PACKAGE.name
    for directory in ('urdf/k1_rev3', 'ros2_control/k1_rev3'):
        shutil.copytree(PACKAGE / directory, package / directory)
    entry = package / 'urdf/k1_rev3/k1.urdf.xacro'
    with patch.object(xacro.substitution_args, '_eval_find',
                      side_effect=lambda name: str(tmp_path / name)):
        xml = xacro.process_file(str(entry), mappings=options.copy())
    runtime = ET.fromstring(xml.toxml())
    standalone = ET.parse(URDF).getroot()
    for tag in ('link', 'joint'):
        expected = [ET.canonicalize(ET.tostring(e), strip_text=True)
                    for e in standalone.findall(tag)]
        actual = [ET.canonicalize(ET.tostring(e), strip_text=True) for e in runtime.findall(tag)]
        assert actual == expected
    if scene:
        assert Path(runtime.findtext('.//param[@name="scene_file"]')) == (
            package / 'mujoco/k1_rev3' / scene)
        assert (SIM / scene).is_file()
        radio = runtime.find('ros2_control[@name="k1_radiomaster_usb"]')
        assert (radio is not None) == (options.get('radiomaster_usb') == 'true')
    else:
        assert {p.text for p in runtime.findall('.//hardware/plugin')} == {
            'mock_components/GenericSystem'}


@pytest.mark.parametrize('model, offsets', [
    ('k1_rev1', ('0', '0')),
    ('k1_rev2', ('433', '-433')),
    ('k1_rev3', ('0', '0')),
])
def test_ankle_pitch_motor_configuration(model, offsets):
    """Check the register parameters generated for both physical ankle-pitch motors."""
    with patch.object(xacro.substitution_args, '_eval_find',
                      side_effect=lambda name: str(PACKAGE.parent / name)):
        xml = xacro.process_file(str(PACKAGE / 'urdf' / model / 'k1.urdf.xacro'))
    root = ET.fromstring(xml.toxml())
    for side, motor_id, expected in zip(('left', 'right'), ('25', '35'), offsets):
        leg = root.find(f"ros2_control[@name='k1_{side}_leg']")
        assert leg.findtext('hardware/plugin') == 'dynamixel_hardware_interface/DynamixelHardware'
        motor = leg.find(f"gpio[@name='dxl{motor_id}']")
        assert motor.findtext("param[@name='ID']") == motor_id
        assert motor.findtext("param[@name='Homing Offset']") == expected


@pytest.mark.parametrize('model', ['k1_rev1', 'k1_rev2', 'k1_rev3'])
def test_physical_channel_timing(model):
    """Reserve extra IMU response time without changing the other five channels."""
    with patch.object(xacro.substitution_args, '_eval_find',
                      side_effect=lambda name: str(PACKAGE.parent / name)):
        xml = xacro.process_file(str(PACKAGE / 'urdf' / model / 'k1.urdf.xacro'))
    channels = ET.fromstring(xml.toxml()).findall('ros2_control')
    assert len(channels) == 6
    ports = {
        'k1_right_arm': 5001, 'k1_left_arm': 5002,
        'k1_left_leg': 5003, 'k1_right_leg': 5004,
        'k1_imu': 5005, 'k1_hat': 5006,
    }
    assert {channel.get('name') for channel in channels} == set(ports)
    for channel in channels:
        assert channel.get('is_async') == 'false'
        assert channel.get('rw_rate') == '1000'
        params = {p.get('name'): p.text for p in channel.findall('hardware/param')}
        port = ports[channel.get('name')]
        assert params['port_name'] == f'dynamixel-hub-udp:192.168.200.200:{port}'
        assert params['dynamixel_hub_service_id'] == '200'
        assert params.get('optimized_sync_read_return_delay_us', '0') == '0'
        assert params.get('optimized_sync_read_transport_us', '0') == '0'
        assert params['optimized_sync_read_period_us'] == '1000'
        assert params['optimized_sync_read_rx_timeout_us'] == '800'
        expected = '-200' if channel.get('name') == 'k1_imu' else '-40'
        assert params['optimized_sync_read_timeout_margin_us'] == expected


@pytest.mark.parametrize('model', ['k1_rev1', 'k1_rev2', 'k1_rev3'])
@pytest.mark.parametrize('sim_mujoco', ['true', 'false'])
def test_lower_body_goal_torque_interfaces(model, sim_mujoco):
    """Expose Goal Torque once per lower-body motor as a command on each K1 revision."""
    with patch.object(xacro.substitution_args, '_eval_find',
                      side_effect=lambda name: str(PACKAGE.parent / name)):
        xml = xacro.process_file(str(PACKAGE / 'urdf' / model / 'k1.urdf.xacro'),
                                 mappings={'sim_mujoco': sim_mujoco})
    root = ET.fromstring(xml.toxml())
    motors = [gpio.get('name') for gpio in root.findall('ros2_control/gpio')
              for _ in gpio.findall("command_interface[@name='Goal Torque']")]
    lower_body = [*range(21, 27), *range(31, 37), 41]
    assert sorted(motors) == [f'dxl{i}' for i in lower_body]
    assert root.find(".//state_interface[@name='Goal Torque']") is None


def test_link_inertials_and_origins_match_mjcf():
    """Require the two physics descriptions to agree link by link in SI units."""
    urdf = ET.parse(URDF).getroot()
    bodies = {b.get('name'): b for b in ET.parse(SIM / 'k1.xml').findall('.//body')}
    assert set(bodies) == {link.get('name') for link in urdf.findall('link')}
    for link in urdf.findall('link'):
        inertial = link.find('inertial')
        body = bodies[link.get('name')].find('inertial')
        assert body.get('mass') == inertial.find('mass').get('value')
        assert body.get('pos') == inertial.find('origin').get('xyz')
        keys = ('ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz')
        assert body.get('fullinertia').split() == [inertial.find('inertia').get(k) for k in keys]
    for joint in urdf.findall('joint'):
        child = joint.find('child').get('link')
        assert bodies[child].get('pos') == joint.find('origin').get('xyz')


def test_assembled_mass_properties():
    """Compare the assembled neutral pose against the independent whole-robot CAD values."""
    mj = pytest.importorskip('mujoco')
    import numpy as np

    model = mj.MjModel.from_xml_path(str(SIM / 'k1.xml'))
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    assert model.nu == 23
    mass = model.body_mass[1:]
    assert mass.sum() == pytest.approx(37.264695, abs=1e-7)
    fixed_base = mj.MjModel.from_xml_path(str(URDF))
    assert fixed_base.nv == 23
    assert fixed_base.nbody == model.nbody
    assert fixed_base.body_mass.sum() == pytest.approx(mass.sum())
    com = np.average(data.xipos[1:], weights=mass, axis=0)
    pelvis = data.xpos[model.body('pelvis').id]
    np.testing.assert_allclose(com - pelvis, (0.0061106996, 0.00014838112, -0.10402856),
                               rtol=0, atol=1e-7)
    # MuJoCo stores principal moments and axes. Bring them to the common COM frame.
    tensor = np.zeros((3, 3))
    for i in range(1, model.nbody):
        rotation = data.ximat[i].reshape(3, 3)
        offset = data.xipos[i] - com
        tensor += rotation @ np.diag(model.body_inertia[i]) @ rotation.T
        tensor += model.body_mass[i] * (np.eye(3) * (offset @ offset) - np.outer(offset, offset))
    expected = ((4.9653267, 0.00046372814, 0.018356589),
                (0.00046372814, 4.6093808, -0.0010200547),
                (0.018356589, -0.0010200547, 0.52804265))
    np.testing.assert_allclose(tensor, expected, rtol=0, atol=1e-6)


def test_ankle_clearance_and_sole_contact():
    """Preserve the fork clearance and the ground contacts under the neutral soles."""
    mj = pytest.importorskip('mujoco')
    model = mj.MjModel.from_xml_path(str(SIM / 'scene.xml'))
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    floor = model.geom('floor').id
    feet = {model.geom(f'{s}_ankle_roll_link_collision_0').id for s in ('left', 'right')}
    supported = set()
    for contact in data.contact:
        assert floor in (contact.geom1, contact.geom2)
        foot = contact.geom2 if contact.geom1 == floor else contact.geom1
        supported.add(foot)
        assert abs(contact.dist) < 1e-4
    assert supported == feet

    # Move the suspended robot clear of the ground for the ankle workspace sweep.
    data.qpos[2] += 0.4
    for pitch in (-45, -30, 0, 30, 45):
        for roll in (-30, -15, 0, 15, 30):
            for side in ('left', 'right'):
                for axis, angle in (('pitch', pitch), ('roll', roll)):
                    joint = model.joint(f'{side}_ankle_{axis}_joint')
                    data.qpos[joint.qposadr[0]] = math.radians(angle)
            mj.mj_forward(model, data)
            assert data.ncon == 0, (pitch, roll)
