"""Testy bloku <ros2_control> w testing/urdf/swerve_test.urdf.xacro (real i mock)."""

import os
import xml.etree.ElementTree as ET

import pytest
import xacro
from ament_index_python.packages import get_package_share_directory

PACKAGE = 'proxima_swerve_hardware'

VARIANTS = [
    {'use_mock_hardware': 'false'},
    {'use_mock_hardware': 'true'},
]


def _variant_id(mappings):
    return ','.join(f'{k}={v}' for k, v in mappings.items())


@pytest.fixture(params=VARIANTS, ids=_variant_id)
def robot(request):
    path = os.path.join(
        get_package_share_directory(PACKAGE), 'testing', 'urdf', 'swerve_test.urdf.xacro'
    )
    doc = xacro.process_file(path, mappings=dict(request.param))
    return ET.fromstring(doc.toxml())


def _urdf_joint_names(robot):
    return {joint.get('name') for joint in robot.findall('joint')}


def _ros2_control_joints(robot):
    return [joint for block in robot.findall('ros2_control') for joint in block.findall('joint')]


def test_ros2_control_joints_exist_in_urdf(robot):
    urdf_joints = _urdf_joint_names(robot)
    control_joints = _ros2_control_joints(robot)
    assert control_joints, 'no joints in <ros2_control>'
    for joint in control_joints:
        assert joint.get('name') in urdf_joints, (
            f'unknown joint in <ros2_control>: {joint.get("name")}'
        )


def test_ros2_control_interfaces(robot):
    for joint in _ros2_control_joints(robot):
        name = joint.get('name')
        commands = [ci.get('name') for ci in joint.findall('command_interface')]
        states = sorted(si.get('name') for si in joint.findall('state_interface'))
        expected_command = 'position' if name.endswith('_swerve_joint') else 'velocity'
        assert commands == [expected_command], f'{name}: command interfaces {commands}'
        assert states == ['position', 'velocity'], f'{name}: state interfaces {states}'


def test_ros2_control_can_ids_unique(robot):
    can_ids = [
        param.text
        for joint in _ros2_control_joints(robot)
        for param in joint.findall('param')
        if param.get('name') == 'can_id'
    ]
    assert len(can_ids) == len(_ros2_control_joints(robot)), 'joint without can_id'
    assert len(can_ids) == len(set(can_ids)), f'duplicate can_id: {can_ids}'
