from pathlib import Path

import pytest
import yaml


PACKAGE = Path(__file__).parents[1]
SOURCE_ROOT = PACKAGE.parent


def test_actions_cover_pick_cargo_and_semantic_placements():
    actions = SOURCE_ROOT / 'interfaces' / 'action'
    for name in (
        'PickObject.action', 'StoreObject.action', 'RetrieveObject.action',
        'PlaceOnTable.action', 'PlaceInContainer.action', 'StackObject.action',
        'PlaceOnShelf.action', 'PlaceAtPose.action', 'PrepareManipulator.action',
    ):
        assert (actions / name).is_file()
    assert not (actions / 'PlaceObject.action').exists()

    table = (actions / 'PlaceOnTable.action').read_text()
    assert 'float32 ws_height_cm' in table
    assert 'bool use_fallback_pose' in table
    assert 'analyze_apriltags' not in table
    assert 'analyze_containers' not in table

    container = (actions / 'PlaceInContainer.action').read_text()
    assert 'uint8 RED=1' in container
    assert 'uint8 BLUE=2' in container
    assert 'float32 ws_height_cm' in container
    stamped_container = (
        SOURCE_ROOT / 'interfaces' / 'msg' / 'ContainerStampedDetection.msg'
    ).read_text()
    assert 'float64 mask_area_px' in stamped_container

    stack = (actions / 'StackObject.action').read_text()
    assert 'int32 support_tag_id' in stack
    assert 'float32 ws_height_cm' in stack
    for action in (
        'PickObject', 'PlaceOnTable', 'StackObject',
        'PlaceOnPrecisionTable',
    ):
        assert 'float64 apriltag_max_depth_m' in (
            actions / f'{action}.action').read_text()
    for action in ('PickObject', 'PlaceOnTable', 'PlaceInContainer', 'StackObject'):
        assert 'interfaces/SceneObservation scene_observation' in (
            actions / f'{action}.action').read_text()

    explicit = (actions / 'PlaceAtPose.action').read_text()
    assert 'geometry_msgs/PoseStamped release_pose' in explicit


def test_scene_analysis_routes_modalities_by_operation():
    source = (
        Path(__file__).parents[1] / 'manipulation' / 'node.py'
    ).read_text()
    table = source.split(
        '    def _execute_place_on_table', 1)[1].split(
        '    def _execute_place_in_container', 1)[0]
    container = source.split(
        '    def _execute_place_in_container', 1)[1].split(
        '    def _execute_stack', 1)[0]
    assert "_analyze_for_operation(\n                    'place_on_table'" in table
    assert "_analyze_for_operation(\n                    'place_in_container'" in container
    assert "'vision_detectors.place_on_table': [" in source
    assert "'table_surface', 'apriltags', 'containers_hsv'" in source
    assert "'vision_detectors.place_in_container': ['containers_hsv']" in source
    parameters = yaml.safe_load(
        (PACKAGE / 'config' / 'manipulation.yaml').read_text()
    )['manipulation_server']['ros__parameters']
    assert parameters['table_apriltag_blocking_enabled'] is False
    assert parameters['vision_detectors.place_on_table'] == [
        'table_surface', 'apriltags', 'containers_hsv']


def test_detector_policy_requires_each_operations_primary_detector():
    from interfaces.msg import SceneObservation
    from manipulation.errors import ConfigurationError
    from manipulation.node import ManipulationServer
    actions = SOURCE_ROOT / 'interfaces' / 'action'

    assert ManipulationServer._parse_detector_names(
        'place_on_table', ['table_surface', 'apriltags']) == (
        SceneObservation.TABLE_SURFACE | SceneObservation.APRILTAGS)
    with pytest.raises(ConfigurationError, match='necessário'):
        ManipulationServer._parse_detector_names('pick', ['containers_hsv'])
    assert ManipulationServer._parse_detector_names(
        'place_on_table', ['table_surface']) == SceneObservation.TABLE_SURFACE
    with pytest.raises(ConfigurationError, match='necessário'):
        ManipulationServer._parse_detector_names('place_on_table', ['apriltags'])

    pick = (actions / 'PickObject.action').read_text()
    assert 'uint8 RECOVERY_OUT_OF_REACH=1' in pick
    assert 'uint8 RECOVERY_MOVEIT_UNREACHABLE=2' in pick
    assert 'geometry_msgs/PoseStamped detected_pose' in pick
    assert 'interfaces/AprilTagStampedDetection[] observed_detections' in pick
    assert '\nint32 tag_id\n' in pick
    for name in (
        'StoreObject.action', 'RetrieveObject.action', 'PlaceOnTable.action',
        'PlaceInContainer.action', 'StackObject.action', 'PlaceOnShelf.action',
        'PlaceAtPose.action',
    ):
        assert 'object_tag_id' not in (actions / name).read_text()

    prepare = (actions / 'PrepareManipulator.action').read_text()
    assert 'bool gripper_loaded' in prepare

    result = (SOURCE_ROOT / 'interfaces' / 'msg' / 'ManipulationResult.msg').read_text()
    assert 'object_tag_id' not in result
    assert 'bool effect_known' in result
    assert 'bool state_known' not in result


def test_server_serializes_actions_and_propagates_cancellation():
    source = (PACKAGE / 'manipulation' / 'node.py').read_text()
    assert 'GoalResponse.REJECT' in source
    assert 'self._busy' in source
    assert 'self._motion.cancelar_objetivo_ativo()' in source
    assert 'MultiThreadedExecutor(num_threads=4)' in source
    assert 'spin_until_future_complete' not in source
    assert 'monitorar_estados_continuamente=False' in source
    assert 'self._motion.iniciar_monitoramento_dos_estados()' in source
    assert 'self._motion.parar_monitoramento_dos_estados()' in source
    assert 'PlaceObject' not in source
    assert 'MissionStateClient' not in source
    assert '_inventory' not in source
    assert 'state_service' not in source
    assert "'container_target_topic'" in source
    assert 'self.container_target_publisher.publish(release_pose)' in source
    for callback in (
        '_execute_place_on_table', '_execute_place_in_container',
        '_execute_stack', '_execute_place_on_shelf', '_execute_place_at_pose',
    ):
        assert callback in source


def test_retrieve_uses_explicit_waypoints_before_and_after_grasp():
    source = (PACKAGE / 'manipulation' / 'node.py').read_text()
    retrieve = source.split('def _execute_retrieve', 1)[1]
    retrieve = retrieve.split('def _validate_target_pose', 1)[0]

    observation = retrieve.index('self._transfer_state(')
    approach_safe = retrieve.index('self._motion.mover_braco_e_garra_para_estados(')
    pre_grip = retrieve.index("slot.safe_state, 'pre_grip'", approach_safe)
    retrieve_pose = retrieve.index(
        'self._arm_state(slot.retrieve_state', pre_grip
    )
    close_gripper = retrieve.index("self._commit_gripper_transition(", retrieve_pose)
    retreat_safe = retrieve.index(
        'self._arm_state(\n                    slot.safe_state', close_gripper
    )

    assert (
        observation < approach_safe < pre_grip < retrieve_pose < close_gripper < retreat_safe
    )
    assert retrieve.count('self._transfer_state(') == 1
    assert 'slot.store_state' not in retrieve
    assert 'self._safe()' not in retrieve


def test_pick_returns_to_approach_before_detection_pose():
    source = (PACKAGE / 'manipulation' / 'node.py').read_text()
    pick = source.split('def _execute_pick', 1)[1]
    pick = pick.split('def _execute_store', 1)[0]

    close_gripper = pick.index("self._commit_gripper_transition(")
    return_approach = pick.index(
        'restricoes_de_pre_pegada(approach_pose)', close_gripper
    )
    return_detection = pick.index('self._transfer_state(', return_approach)

    assert close_gripper < return_approach < return_detection
    assert 'executar_trajetoria_invertida' not in pick


def test_launch_installs_profiles_from_package_share():
    source = (PACKAGE / 'launch' / 'manipulation.launch.py').read_text()
    assert "FindPackageShare('manipulation')" in source
    assert "'profiles_file': profiles" in source
    assert "'cargo_slots_file': cargo" in source


def test_installed_interfaces_match_manipulation_startup_contract():
    from manipulation.node import _interfaces_are_compatible

    assert _interfaces_are_compatible()
