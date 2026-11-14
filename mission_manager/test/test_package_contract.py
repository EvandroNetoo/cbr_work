from pathlib import Path

import yaml


PACKAGE = Path(__file__).parents[1]
SOURCE_ROOT = PACKAGE.parent


def test_ros_package_and_execute_action_are_registered():
    package_xml = (PACKAGE / 'package.xml').read_text()
    setup = (PACKAGE / 'setup.py').read_text()
    cmake = (SOURCE_ROOT / 'interfaces' / 'CMakeLists.txt').read_text()

    assert '<name>mission_manager</name>' in package_xml
    assert '<exec_depend>nav2_msgs</exec_depend>' in package_xml
    assert 'mission_manager_node = mission_manager.node:main' in setup
    assert 'action/ExecuteMission.action' in cmake


def test_package_stays_minimal_and_uses_existing_actions():
    source = (PACKAGE / 'mission_manager' / 'node.py').read_text()

    assert 'NavigateToPose' in source
    assert 'FollowWall' in source
    assert 'MoveToDistance' not in source
    assert 'PrepareManipulator.Goal.NAVIGATION' in source
    assert 'self._current_step_index' in source
    assert 'self._current_location' in source
    assert 'WorldState' in source
    assert 'self._world_state.reset()' in source
    assert '_reconcile_manipulation_result' in source
    assert 'object_tag_id' not in source
    assert 'ManageManipulationState' not in source
    assert not (SOURCE_ROOT / 'manipulation' / 'manipulation' / 'state_client.py').exists()
    assert not (PACKAGE / 'mission_manager' / 'planners').exists()


def test_launch_resolves_installed_arena_and_plan_directory():
    source = (PACKAGE / 'launch' / 'mission_manager.launch.py').read_text()

    assert "FindPackageShare('mission_manager')" in source
    assert "'arena_file': arena" in source
    assert "'plans_directory': plans" in source


def test_execute_mission_contract_reports_step_and_completion():
    action = (
        SOURCE_ROOT / 'interfaces' / 'action' / 'ExecuteMission.action'
    ).read_text()

    assert 'string plan_id' in action
    assert 'uint32 completed_steps' in action
    assert 'string failed_step_id' in action
    assert 'uint32 current_step_index' in action
    assert 'string operation' in action


def test_apriltag_table_margin_defaults_to_twenty_centimeters():
    config = yaml.safe_load(
        (PACKAGE / 'config' / 'mission_manager.yaml').read_text())
    parameters = config['mission_manager']['ros__parameters']

    assert parameters['apriltag_table_distance_margin_cm'] == 20.0


def test_follow_wall_safety_parameters_are_enabled_by_default():
    config = yaml.safe_load(
        (PACKAGE / 'config' / 'mission_manager.yaml').read_text())
    parameters = config['mission_manager']['ros__parameters']

    assert parameters['follow_wall.max_alignment_error_mm'] == 100
    assert parameters['follow_wall.alignment_error_ignore_sec'] == 1.0
    assert parameters['follow_wall.alignment_recovery_distance_mm'] == 100
    assert parameters['follow_wall.minimum_lateral_clearance_mm'] == 10
    assert parameters['navigation_pose_recovery_wait_s'] == 2.0
    assert parameters['navigation_pose_recovery_radius_m'] == 0.5
    assert 'place_at_pose_action' not in parameters

    arena = yaml.safe_load((PACKAGE / 'config' / 'arena.yaml').read_text())
    departure = arena['departure_defaults']
    assert departure['max_alignment_error_mm'] == 0
    assert departure['alignment_recovery_distance_mm'] == 0
    assert departure['minimum_lateral_clearance_mm'] == 10
