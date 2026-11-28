"""First-layer stack verification with fresh scenes and inventory transitions."""

import copy

from interfaces.action import AnalyzeScene, PickObject, StackObject
from interfaces.msg import ManipulationResult, SceneObservation
import pytest

from mission_manager.errors import MissionCanceled, StepFailed
from mission_manager.models import Plan, Step, TagObservation
from mission_manager.node import MissionManager
from mission_manager.world_state import EMPTY
from test_visit_executor import detection, outcome, simulated_manager


def cube(x=0.0, z=0.04):
    tag = detection(5)
    tag.pose.position.x = x
    tag.pose.position.z = z
    return tag


def setup_check(readings, *, support_visible=True):
    manager, _, _, _ = simulated_manager(Plan('stack_check', ()))
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    support = detection(14)
    manager._tag_observations[('WS_1', 14)] = TagObservation(
        'WS_1', 200., 0., 200, 0., support)
    manager._placed_tag_viewpoints[('WS_1', 5)] = (200., 0.)
    placement = outcome(StackObject, ManipulationResult.LOCATION_DESTINATION)
    placement.placed_pose.header.frame_id = 'arm_base_link'
    placement.placed_pose.pose.orientation.w = 1.0
    manager._remember_stack_placement(5, placement)
    manager._remember_stack_alignment(5, 14)
    manager._last_delivery_action = 'stack'
    events = []
    scenes = iter(readings)

    def observe(goal):
        assert goal.requested_detectors == AnalyzeScene.Goal.APRILTAGS
        assert manager._world_state.snapshot()[:2] == (True, EMPTY)
        events.append('observe')
        item = next(scenes)
        result = AnalyzeScene.Result()
        result.frames_processed = result.frames_with_base_transform = 10
        result.best_apriltags_base = ([support] if support_visible else []) + (
            [] if item is None else [item])
        return result

    def pick(step, timeout):
        assert step.tag_id == 5 and step.action == 'pick'
        assert manager._last_stack_placement is None
        events.append('pick')
        manager._world_state.commit_pick(5)

    def place(step, goal, tag_id, timeout):
        assert step.support_tag_id == goal.support_tag_id == 14
        assert manager._world_state.require_gripper_object() == 5
        events.append('place')
        manager._world_state.commit_place()
        manager._remember_stack_placement(5, placement)
        manager._remember_stack_alignment(5, 14)
        manager._remember_placed_tag_viewpoint(5)
        # A successful tag-relative placement observes its reference again.
        manager._tag_observations[('WS_1', 14)] = TagObservation(
            'WS_1', 200., 0., 200, 0., support)

    manager._vision_client.responder = observe
    manager._execute_pick = pick
    manager._execute_stack_with_search = place
    step = Step('stack5', 'stack', tag_id=5, support_tag_id=14)
    goal = StackObject.Goal(support_tag_id=14)
    return manager, step, goal, events


@pytest.mark.parametrize('reading', [None, cube(0.03, 0.5), cube(0.05)])
def test_missing_or_in_range_cube_preserves_placement(reading):
    manager, step, goal, events = setup_check([reading])
    # A stale visible cube must never override absence in the new scene.
    manager._tag_observations[('WS_1', 5)] = TagObservation(
        'WS_1', 200., 0., 200, 0., cube(0.3))
    before = copy.deepcopy(manager._last_stack_placement)
    manager._verify_first_stack_placement(step, goal, 5, 120.)
    assert events == ['observe']
    assert manager._last_stack_placement == before


@pytest.mark.parametrize('support_visible', [True, False])
def test_distant_first_cube_is_repicked_and_checked_again(support_visible):
    manager, step, goal, events = setup_check([cube(0.15), cube(0.02)],
                                             support_visible=support_visible)
    manager._verify_first_stack_placement(step, goal, 5, 120.)
    assert events == ['observe', 'pick', 'place', 'observe']
    assert manager._world_state.snapshot()[:2] == (True, EMPTY)
    assert manager._stack_previous_pose(5) is not None


def test_repeated_misplacement_fails_without_retaining_bad_pose():
    manager, step, goal, events = setup_check([cube(0.2)] * 3)
    with pytest.raises(StepFailed, match='após 2 correções'):
        manager._verify_first_stack_placement(step, goal, 5, 120.)
    assert events.count('pick') == events.count('place') == 2
    assert manager._stack_previous_pose(5) is None
    assert not manager._stack_is_aligned(5)
    assert manager._world_state.snapshot()[:2] == (True, EMPTY)


def test_support_memory_from_another_base_position_is_rejected():
    manager, step, goal, events = setup_check([cube(0.1)], support_visible=False)
    manager._current_lateral_position_mm = 100.
    with pytest.raises(StepFailed, match='sem pose da tag de suporte'):
        manager._verify_first_stack_placement(step, goal, 5, 120.)
    assert events == ['observe']


def test_cancellation_prevents_observation_and_pick():
    manager, step, goal, events = setup_check([cube(0.1)])
    manager._cancel_event.set()
    with pytest.raises(MissionCanceled):
        manager._verify_first_stack_placement(step, goal, 5, 120.)
    assert events == []


def test_correction_through_child_actions_then_second_cube_uses_previous_pose():
    far, near = cube(0.15), cube(0.01)
    far.color = near.color = 1
    manager, step, _goal, events = setup_check([far, near])
    # Exercise the real pick/place wrappers and their physical-state commits.
    manager._execute_pick = MissionManager._execute_pick.__get__(manager)
    manager._execute_stack_with_search = MissionManager._execute_stack_with_search.__get__(manager)
    support = detection(14)

    def place(goal):
        held = manager._world_state.require_gripper_object()
        result = outcome(StackObject, ManipulationResult.LOCATION_DESTINATION)
        result.placed_pose.header.frame_id = 'arm_base_link'
        result.placed_pose.pose.orientation.w = 1.0
        result.placed_pose.pose.position.z = 0.10 if held == 5 else 0.14
        result.scene_observation.completed = True
        result.scene_observation.requested_detectors = SceneObservation.APRILTAGS
        result.scene_observation.apriltags = [support]
        events.append(('stack', held, goal.support_tag_id, goal.has_previous_placed_pose))
        return result

    def pick(goal):
        assert goal.tag_id == 5 and goal.use_observed_detection
        result = outcome(PickObject, ManipulationResult.LOCATION_GRIPPER)
        result.used_observed_detection = True
        events.append(('pick', goal.tag_id))
        return result

    manager._stack_client.responder = place
    manager._pick_client.responder = pick
    # Start away from lateral zero. Pickup memory for the support points to
    # zero, but correcting the cube must preserve the existing stack alignment.
    manager._current_lateral_position_mm = 125.0
    manager._stack_alignment = None
    manager._remember_stack_alignment(5, 14)
    moves = []
    manager._move_to_table_position = lambda *args: moves.append(args)
    manager._world_state.commit_pick(5)
    manager._execute_manipulation(step)
    manager._world_state.commit_pick(6)
    manager._execute_manipulation(Step('stack6', 'stack', tag_id=6, support_tag_id=5))
    assert events == [
        ('stack', 5, 14, False), 'observe', ('pick', 5),
        ('stack', 5, 14, False), 'observe', ('stack', 6, 5, True),
    ]
    assert manager._world_state.snapshot()[:2] == (True, EMPTY)
    assert moves == []
    assert manager._current_lateral_position_mm == 125.0
