"""Offline validation of the MoveIt configuration files."""
import os
import xml.etree.ElementTree as ET

import pytest
import yaml

from so_arm_101_description.limits import load_joint_limits


BASE_DIR = os.path.join(os.path.dirname(__file__), '..')
CONFIG_DIR = os.path.join(BASE_DIR, 'config')
URDF_PATH = os.path.join(
    BASE_DIR, '..', 'so_arm_101_description', 'urdf',
    'so_101.urdf.xacro')


def test_srdf_matches_urdf_root_arm_chains_and_tcps():
    root = ET.parse(os.path.join(CONFIG_DIR, 'so_arm_101.srdf')).getroot()
    for element in root.iter():
        for key, value in element.attrib.items():
            element.attrib[key] = value.replace(
                '$(arg arm_base_link_name)', 'arm_base_link')
    urdf = ET.parse(URDF_PATH).getroot().find(
        '{http://www.ros.org/wiki/xacro}macro[@name="so_101_arm"]')
    for element in urdf.iter():
        for key, value in element.attrib.items():
            element.attrib[key] = value.replace(
                '${arm_base_link_name}', 'arm_base_link')
    arm_chain = root.find("group[@name='arm']/chain")
    container_chain = root.find("group[@name='arm_container']/chain")
    world_joint = urdf.find(".//joint[@name='world_to_base']")
    assert root.find('virtual_joint') is None
    assert world_joint.attrib['type'] == 'fixed'
    assert world_joint.find('parent').attrib['link'] == 'world'
    assert world_joint.find('child').attrib['link'] == 'arm_base_link'
    assert arm_chain.attrib == {
        'base_link': 'arm_base_link', 'tip_link': 'gripper_tcp'}
    assert container_chain.attrib == {
        'base_link': 'arm_base_link', 'tip_link': 'gripper_tcp_near'}
    tcp_joint = urdf.find(".//joint[@name='link5_to_gripper_tcp']")
    assert tcp_joint.attrib['type'] == 'fixed'
    assert tcp_joint.find('parent').attrib['link'] == 'link5_1'
    assert tcp_joint.find('child').attrib['link'] == 'gripper_tcp'
    assert tcp_joint.find('origin').attrib == {
        'xyz': '0 -0.12 0', 'rpy': '0 0 0'}
    near_tcp_joint = urdf.find(
        ".//joint[@name='link5_to_gripper_tcp_near']")
    assert near_tcp_joint.attrib['type'] == 'fixed'
    assert near_tcp_joint.find('parent').attrib['link'] == 'link5_1'
    assert near_tcp_joint.find('child').attrib['link'] == 'gripper_tcp_near'
    assert near_tcp_joint.find('origin').attrib == {
        'xyz': '0 -0.07 0', 'rpy': '0 0 0'}


def test_moveit_controllers_match_ros2_control():
    path = os.path.join(CONFIG_DIR, 'moveit_controllers.yaml')
    data = yaml.safe_load(open(path))
    controllers = data['moveit_simple_controller_manager']
    assert controllers['controller_names'] == ['arm_controller', 'gripper_controller']
    assert controllers['arm_controller']['type'] == 'FollowJointTrajectory'
    assert controllers['arm_controller']['joints'] == [
        'base_link_to_link1', 'link1_to_link2', 'link2_to_link3',
        'link3_to_link4', 'link4_to_link5',
    ]
    assert controllers['gripper_controller']['type'] == 'FollowJointTrajectory'
    assert controllers['gripper_controller']['joints'] == ['right_clamp']


def test_all_arm_joints_have_acceleration_overrides():
    data = yaml.safe_load(open(os.path.join(CONFIG_DIR, 'joint_limits.yaml')))
    limits = data['joint_limits']
    for name in (
        'base_link_to_link1', 'link1_to_link2', 'link2_to_link3',
        'link3_to_link4', 'link4_to_link5',
    ):
        assert limits[name]['has_acceleration_limits'] is True
        assert limits[name]['max_acceleration'] > 0.0


def test_apriltag_observation_states_keep_default_legacy_and_shelf_poses():
    root = ET.parse(os.path.join(CONFIG_DIR, 'so_arm_101.srdf')).getroot()

    def values(name):
        state = root.find(f"group_state[@name='{name}'][@group='arm']")
        assert state is not None
        return [float(joint.attrib['value']) for joint in state.findall('joint')]

    assert values('detect_apriltags_inclined') == pytest.approx([
        -0.0174532925, 0.0, 1.3962634016, -1.0471975512, 1.5707963268,
    ])
    default = [0.0, 0.0, 1.396263, -1.22173, 1.5707963268]
    assert values('detect_apriltags') == pytest.approx(default)
    assert values('detect_apriltags_shelf') == pytest.approx(default)


def test_kinematics_uses_position_only_kdl_for_both_arm_tcps():
    data = yaml.safe_load(open(os.path.join(CONFIG_DIR, 'kinematics.yaml')))
    for group in ('arm', 'arm_container'):
        assert data[group]['kinematics_solver'] == (
            'kdl_kinematics_plugin/KDLKinematicsPlugin')
        assert data[group]['position_only_ik'] is True


def test_ompl_configures_both_arm_tcp_groups():
    data = yaml.safe_load(open(os.path.join(CONFIG_DIR, 'ompl_planning.yaml')))
    for group in ('arm', 'arm_container'):
        assert data[group]['planner_configs'] == ['RRTConnect']
        assert data[group]['longest_valid_segment_fraction'] == 0.01


def test_gripper_named_states_match_visual_motion():
    root = ET.parse(os.path.join(CONFIG_DIR, 'so_arm_101.srdf')).getroot()
    states = {}
    for state in root.findall("group_state[@group='gripper']"):
        states[state.attrib['name']] = float(
            state.find("joint[@name='right_clamp']").attrib['value'])
    assert states['open'] == 0.037
    assert states['pre_grip'] == 0.037
    assert states['closed'] == 0.0


@pytest.mark.parametrize(
    ('state_name', 'expected'),
    (
        (
            'deposit_cube_left',
            [1.6580627894, 0.8028514559, -0.9424777961,
             -1.5533430343, 1.6406094969],
        ),
        (
            'safe_cube_left',
            [1.6580627894, 1.2217304764, -0.5235987756,
             -1.7627825445, 1.5707963268],
        ),
        (
            'pick_cube_left',
            [1.6755160819, 0.9599310886, -1.0995574288,
             -1.4137166941, 1.5707963268],
        ),
    ),
)
def test_left_cargo_named_states_use_requested_joint_values(state_name,
                                                             expected):
    root = ET.parse(os.path.join(CONFIG_DIR, 'so_arm_101.srdf')).getroot()
    state = root.find(f"group_state[@name='{state_name}'][@group='arm']")
    assert state is not None
    values = [float(joint.attrib['value']) for joint in state.findall('joint')]
    assert values == pytest.approx(expected)


@pytest.mark.parametrize(
    ('state_name', 'expected'),
    (
        (
            'deposit_cube_right',
            [-1.6580627894, 0.8028514559, -0.9424777961,
             -1.5533430343, 1.6406094969],
        ),
        (
            'safe_cube_right',
            [-1.6580627894, 1.2217304764, -0.5235987756,
             -1.7627825445, 1.5707963268],
        ),
        (
            'pick_cube_right',
            [-1.6755160819, 0.9599310886, -1.0995574288,
             -1.4137166941, 1.5707963268],
        ),
    ),
)
def test_right_cargo_named_states_use_measured_joint_values(state_name, expected):
    root = ET.parse(os.path.join(CONFIG_DIR, 'so_arm_101.srdf')).getroot()
    state = root.find(f"group_state[@name='{state_name}'][@group='arm']")
    assert state is not None
    values = [float(joint.attrib['value']) for joint in state.findall('joint')]
    assert values == pytest.approx(expected)


def test_gripper_group_contains_actuated_and_mimic_joints():
    root = ET.parse(os.path.join(CONFIG_DIR, 'so_arm_101.srdf')).getroot()
    joints = root.findall("group[@name='gripper']/joint")
    assert [joint.attrib['name'] for joint in joints] == [
        'right_clamp', 'left_clamp']
    end_effector = root.find("end_effector[@name='gripper']")
    assert end_effector.attrib['parent_group'] == 'arm'


def test_gripper_planning_limits_only_add_numeric_tolerance():
    data = yaml.safe_load(open(os.path.join(CONFIG_DIR, 'joint_limits.yaml')))
    right = data['joint_limits']['right_clamp']
    left = data['joint_limits']['left_clamp']
    model_limits = load_joint_limits()
    assert right['min_position'] == -1e-6
    assert right['max_position'] == 0.037001
    assert left['min_position'] == -0.037001
    assert left['max_position'] == 1e-6
    assert model_limits['right_clamp']['min_position'] == 0.0
    assert model_limits['right_clamp']['max_position'] == 0.037
    assert model_limits['right_clamp']['max_velocity'] == 0.05
    assert model_limits['left_clamp']['min_position'] == -0.037
    assert model_limits['left_clamp']['max_position'] == 0.0
