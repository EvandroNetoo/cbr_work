"""Exercise post-release checks through real action messages and world state."""

from dataclasses import replace
import math
from types import SimpleNamespace as NS

from interfaces.action import AnalyzeScene, CorrectPrecisionPlacement, PickObject, PlaceOnPrecisionTable
from interfaces.msg import ManipulationResult
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters
from rclpy.task import Future
from manipulation.precision_correction import CorrectionConfig, plan_correction
from mission_manager.errors import ActionUncertain, MissionCanceled, StepFailed
from mission_manager.models import Plan, Step, TagObservation, Visit
from mission_manager.world_state import EMPTY
import pytest

from test_visit_executor import completed_future, detection, outcome, simulated_manager, SimulatedActionClient


def cube(tag=7, *, roll=0.0, pitch=10.0, yaw=0.0, y=-.25):
    tag = detection(tag)
    tag.pose.position.y = y
    tag.pose.position.z = .10
    r, p, z = (math.radians(a)/2 for a in (roll, pitch, yaw))
    cr, cp, cz = math.cos(r), math.cos(p), math.cos(z)
    sr, sp, sz = math.sin(r), math.sin(p), math.sin(z)
    q = tag.pose.orientation
    q.x, q.y = sr*cp*cz-cr*sp*sz, cr*sp*cz+sr*cp*sz
    q.z, q.w = cr*cp*sz-sr*sp*cz, cr*cp*cz+sr*sp*sz
    return tag


def manager_for_checks(scenes):
    plan = Plan('correction', (Visit('pp', 'PP_1', ()),))
    manager, navs, events, _ = simulated_manager(plan)
    manager._current_location = 'PP_1'
    manager._operation_max_attempts = 1
    manager._pp_reference_ids_by_area = {'PP_1': {101}}
    manager._mission_failures = []
    readings = iter(scenes)
    last = [None]

    def observe(goal):
        assert goal.requested_detectors == AnalyzeScene.Goal.APRILTAGS
        item = next(readings, last[0])
        last[0] = item
        events.append(('verify', None if item is None or isinstance(item, Exception) else item.id))
        if isinstance(item, Exception):
            raise item
        result = AnalyzeScene.Result()
        result.frames_processed = result.frames_with_base_transform = 10
        reference = detection(101)
        reference.pose.position.y = -.25 - manager._arena.precision_perception.placement_offset_y_m
        result.best_apriltags_base = [reference] + ([] if item is None else [item])
        return result

    def push(goal):
        assert manager._world_state.snapshot()[:2] == (True, EMPTY)
        assert goal.use_observed_detection
        assert goal.observed_detection == last[0]
        assert not hasattr(goal, 'tilt_threshold_deg')
        events.append(('push', goal.tag_id))
        result = outcome(CorrectPrecisionPlacement, ManipulationResult.LOCATION_DESTINATION)
        result.push_executed = True
        result.used_observed_detection = True
        return result

    def place(goal):
        held = manager._world_state.require_gripper_object()
        events.append(('replace', held, goal.reference_tag_id))
        assert goal.reference_tag_id == 101
        return outcome(PlaceOnPrecisionTable, ManipulationResult.LOCATION_DESTINATION)

    manager._vision_client.responder = observe
    manager._correct_precision_client = SimulatedActionClient(push)
    manager._place_precision_client = SimulatedActionClient(place)
    manager._report_scheduled_operation = lambda *_args: None
    # Keep reference placement search in these tests at the current viewpoint.
    manager._pp_aligned_reference = ('PP_1', 101, 200., 0.)
    step = Step('place7', 'place_on_precision_table', tag_id=7, reference_tag_id=101)
    return manager, step, events


@pytest.mark.parametrize('reading', [None, cube(pitch=0), cube(pitch=2)])
def test_missing_or_level_cube_is_accepted_without_push_or_repick(reading):
    manager, step, events = manager_for_checks([reading])
    # A stale memory is intentionally present. Fresh absence must win.
    manager._tag_observations[('PP_1', 7)] = TagObservation(
        'PP_1', 200., 0., 200, 0., cube())
    manager._verify_precision_placement(step, 7, 1.)
    assert not manager._precision_pending()
    assert not manager._mission_failures
    assert not manager._correct_precision_client.goals
    assert not manager._pick_client.goals
    assert [e[0] for e in events] == ['verify']


def test_explicit_precision_deposit_runs_post_release_check_with_empty_gripper():
    manager, step, events = manager_for_checks([None])
    manager._world_state.commit_pick(7, 'WS_1')
    manager._execute_manipulation(step)
    assert [e[0] for e in events] == ['replace', 'verify']
    assert manager._world_state.snapshot()[:2] == (True, EMPTY)
    assert not manager._mission_failures


def test_common_table_fallback_skips_precision_check():
    manager, step, events = manager_for_checks([None])
    manager._world_state.commit_pick(7, 'WS_1')
    def fallback(*_args):
        manager._world_state.commit_place()
        manager._last_delivery_action = 'place_on_table_fallback'
    manager._execute_precision_with_search = fallback
    manager._execute_manipulation(step)
    assert not events
    assert not manager._precision_pending()


def test_threshold_comes_from_manipulation_and_runtime_updates_are_observed():
    manager, step, events = manager_for_checks([cube(pitch=5)])
    remote = manager._manipulation_parameters_client
    remote.threshold = 6.0
    _, geometry = manager._precision_observe_cube(7)
    assert not geometry.poses
    remote.threshold = 4.0
    _, geometry = manager._precision_observe_cube(7)
    assert geometry.poses
    assert len(remote.requests) == 2
    assert not hasattr(manager, '_precision_tilt_threshold_deg')


@pytest.mark.parametrize('threshold', [-1., 90., float('nan'), float('inf')])
def test_invalid_remote_threshold_is_a_verification_failure(threshold):
    manager, step, events = manager_for_checks([cube()])
    manager._manipulation_parameters_client.threshold = threshold
    manager._verify_precision_placement(step, 7, 1.)
    assert ('PP_1', 7) in manager._precision_pending()
    assert not manager._correct_precision_client.goals
    assert 'Limiar de inclinação em manipulation' in manager._mission_failures[0][1]


def test_unavailable_parameter_service_never_substitutes_a_local_threshold():
    manager, step, events = manager_for_checks([cube()])
    manager._manipulation_parameters_client.available = False
    manager._verify_precision_placement(step, 7, 1.)
    assert ('PP_1', 7) in manager._precision_pending()
    assert not manager._correct_precision_client.goals
    assert 'parâmetros' in manager._mission_failures[0][1]


@pytest.mark.parametrize('values', [[], [ParameterValue()], [ParameterValue(
    type=ParameterType.PARAMETER_STRING, string_value='3')]])
def test_missing_or_non_numeric_remote_threshold_is_rejected(values):
    manager, step, events = manager_for_checks([cube()])
    manager._manipulation_parameters_client.call_async = lambda _request: completed_future(
        GetParameters.Response(values=values))
    with pytest.raises(StepFailed):
        manager._precision_tilt_threshold()


def test_zero_remote_threshold_is_supported():
    manager, step, events = manager_for_checks([cube(pitch=.1)])
    manager._manipulation_parameters_client.threshold = 0.0
    _, geometry = manager._precision_observe_cube(7)
    assert geometry.poses


@pytest.mark.parametrize('error', [TimeoutError('parameter timeout'), MissionCanceled('cancel')])
def test_parameter_read_timeout_or_cancel_cancels_pending_future(error):
    manager, step, events = manager_for_checks([])
    future = Future()
    manager._manipulation_parameters_client.call_async = lambda _request: future
    def wait(*_args):
        raise error
    manager._wait_future = wait
    expected = MissionCanceled if isinstance(error, MissionCanceled) else StepFailed
    with pytest.raises(expected):
        manager._precision_tilt_threshold()
    assert future.cancelled()


@pytest.mark.parametrize('after_push', [None, cube(pitch=0)])
def test_successful_push_is_reobserved_and_does_not_repick(after_push):
    manager, step, events = manager_for_checks([cube(), after_push])
    manager._verify_precision_placement(step, 7, 1.)
    assert [e[0] for e in events] == ['verify', 'push', 'verify']
    assert not manager._precision_pending()
    assert not manager._mission_failures
    assert manager._world_state.snapshot() == (True, EMPTY, {'left': EMPTY, 'right': EMPTY})


@pytest.mark.parametrize('cycles', [1, 2, 3])
def test_still_tilted_has_exact_cycle_budget_and_same_slot_replacements(cycles):
    manager, step, events = manager_for_checks([cube()])
    manager._precision_placement_cycles = cycles
    manager._verify_precision_placement(step, 7, 1.)
    assert len(manager._correct_precision_client.goals) == cycles
    assert len(manager._pick_client.goals) == cycles - 1
    assert len(manager._place_precision_client.goals) == cycles - 1
    assert all(goal.reference_tag_id == 101 for goal in manager._place_precision_client.goals)
    assert all(goal.tag_id == 7 for goal in manager._pick_client.goals)
    assert ('PP_1', 7) in manager._precision_pending()
    assert len(manager._mission_failures) == 1
    assert manager._world_state.snapshot() == (True, EMPTY, {'left': EMPTY, 'right': EMPTY})
    assert sum(e[0] == 'verify' for e in events) == 2*cycles


def test_second_deposit_level_skips_second_push():
    manager, step, events = manager_for_checks([cube(), cube(), cube(pitch=0)])
    manager._verify_precision_placement(step, 7, 1.)
    assert len(manager._correct_precision_client.goals) == 1
    assert len(manager._pick_client.goals) == len(manager._place_precision_client.goals) == 1
    assert not manager._precision_pending()
    assert not manager._mission_failures


@pytest.mark.parametrize('roll,pitch,yaw,expected', [
    (10, 0, 0, True), (-10, 0, 0, False), (0, 10, 0, False),
    (0, 10, -90, True), (0, 10, 90, False), (7, 5, 35, True),
])
def test_front_high_uses_complete_orientation_in_arm_frame(roll, pitch, yaw, expected):
    item = cube(roll=roll, pitch=pitch, yaw=yaw)
    geometry = plan_correction(item.pose, CorrectionConfig())
    manager, _step, _events = manager_for_checks([])
    assert manager._precision_front_high(item, geometry) is expected


@pytest.mark.parametrize('failure', [MissionCanceled('cancel'), ActionUncertain('timeout')])
def test_push_cancellation_or_uncertainty_propagates_without_inventory_commit(failure):
    manager, step, events = manager_for_checks([cube()])
    before = manager._world_state.snapshot()
    def fail(_goal):
        raise failure
    manager._correct_precision_client.responder = fail
    with pytest.raises(type(failure)):
        manager._verify_precision_placement(step, 7, 1.)
    assert manager._world_state.snapshot() == before
    assert not manager._precision_correction_active
    assert not manager._place_precision_client.goals


def test_failed_analysis_is_pending_and_is_not_treated_as_tag_absence():
    manager, step, events = manager_for_checks([StepFailed('no frames')])
    manager._verify_precision_placement(step, 7, 1.)
    assert ('PP_1', 7) in manager._precision_pending()
    assert not manager._correct_precision_client.goals


@pytest.mark.parametrize('frames,transformed,expected', [
    (0, 0, 'sem imagens processadas'),
    (5, 0, 'imagens processadas, mas sem TF válido'),
])
def test_post_push_verification_distinguishes_missing_images_from_missing_tf(frames, transformed, expected):
    manager, step, events = manager_for_checks([cube()])
    original = manager._vision_client.responder
    count = 0
    def observe(goal):
        nonlocal count
        count += 1
        if count == 1:
            return original(goal)
        return AnalyzeScene.Result(frames_processed=frames, frames_with_base_transform=transformed)
    manager._vision_client.responder = observe

    manager._verify_precision_placement(step, 7, 1.)

    assert len(manager._correct_precision_client.goals) == 1
    assert not manager._pick_client.goals
    assert ('PP_1', 7) in manager._precision_pending()
    assert expected in manager._mission_failures[0][1]
    assert f'frames={frames}' in manager._mission_failures[0][1]


def test_one_valid_empty_frame_after_push_accepts_placement():
    manager, step, events = manager_for_checks([cube()])
    original = manager._vision_client.responder
    count = 0
    def observe(goal):
        nonlocal count
        count += 1
        if count == 1:
            return original(goal)
        return AnalyzeScene.Result(frames_processed=1, frames_with_base_transform=1)
    manager._vision_client.responder = observe

    manager._verify_precision_placement(step, 7, 1.)

    assert len(manager._correct_precision_client.goals) == 1
    assert not manager._pick_client.goals
    assert not manager._precision_pending()
    assert not manager._mission_failures


def test_recovery_absence_clears_only_the_corresponding_cube_failure():
    manager, step, events = manager_for_checks([None])
    manager._defer_precision_placement(step, 'still tilted')
    manager._mission_failures.append(('unrelated', 'preserve'))
    manager._verify_precision_placement(step, 7, 1., initial_place_done=False)
    assert not manager._precision_pending()
    assert manager._mission_failures == [('unrelated', 'preserve')]
    assert not manager._pick_client.goals


def test_recovery_session_has_two_fresh_deposits_after_finding_tilted_cube():
    manager, step, events = manager_for_checks([cube()])
    manager._verify_precision_placement(step, 7, 1., initial_place_done=False)
    assert len(manager._pick_client.goals) == len(manager._place_precision_client.goals) == 2
    assert len(manager._correct_precision_client.goals) == 2
    assert len(manager._mission_failures) == 1


@pytest.mark.parametrize('rounds', [0, 1, 2])
@pytest.mark.parametrize('finish', [False, True])
def test_global_rounds_revisit_pending_cubes_after_normal_route(rounds, finish):
    manager, step, events = manager_for_checks([cube()])
    manager._mission_recovery_rounds = rounds
    # Exercise the real global recovery orchestrator; route internals have
    # their own child-action test below. Each route pass deposits only once.
    passes = []
    def route(_handle, _plan, _scheduler, state, *_args, recovery=False):
        passes.append(recovery)
        if not recovery:
            events.append(('normal_place',))
            manager._verify_precision_placement(step, 7, 1.)
            manager._current_location = 'WS_1'
            events.append(('normal_route_finished',))
        return state, set()
    manager._run_route = route
    plan = Plan('rounds', (Visit('pp', 'PP_1', ()),), finish=finish)
    manager._run_plan(NS(publish_feedback=lambda _: None), plan)
    assert passes == [False] + [True]*rounds
    assert len(manager._correct_precision_client.goals) == 2*(rounds + 1)
    assert len(manager._pick_client.goals) == 1 + 2*rounds
    assert len(manager._mission_failures) == 1
    assert ('PP_1', 7) in manager._precision_pending()
    if rounds:
        completed = events.index(('normal_route_finished',))
        assert sum(e[0] == 'push' for e in events[:completed]) == 2
        assert sum(e[0] == 'push' for e in events[completed:]) == 2*rounds
        assert sum(e[0] == 'pick' for e in events[completed:]) == 2*rounds


def test_each_pending_cube_gets_a_session_before_next_global_round():
    manager, step, events = manager_for_checks([cube()])
    manager._defer_precision_placement(step, 'tilted')
    manager._defer_precision_placement(replace(step, tag_id=8, reference_tag_id=102), 'tilted')
    attempts = []
    def session(step, tag_id, _timeout, **kwargs):
        assert not kwargs['initial_place_done']
        attempts.append((tag_id, step.reference_tag_id))
    manager._verify_precision_placement = session
    manager._recover_precision_placements(None, Plan('test', ()))
    assert attempts == [(7, 101), (8, 102)]


@pytest.mark.parametrize('resolve_on_revisit', [False, True])
def test_real_organization_continues_route_then_revisits_only_tilted_cube(resolve_on_revisit):
    final = {101: 1, 102: 2, 103: None}
    visit = Visit('pp', 'PP_1', (), None, tuple(final.items()))
    plan = Plan('integrated', (visit, Visit('next', 'WS_1', ())), finish=True)
    manager, navs, _events, _ = simulated_manager(plan)
    manager._mission_recovery_rounds = 1
    manager._operation_max_attempts = 1
    board = {101: 2, 102: 1, 103: None}
    tilted = set()
    operations = []

    def scene(goal):
        assert goal.requested_detectors == AnalyzeScene.Goal.APRILTAGS
        result = AnalyzeScene.Result(frames_processed=10, frames_with_base_transform=10)
        items = []
        for reference, identifier in board.items():
            ref = detection(reference)
            ref.pose.position.x = (reference-100)*.10 + manager._current_lateral_position_mm/1000
            ref.pose.position.y = -.02-manager._current_wall_distance_mm/1000
            ref.pose.position.z = .02
            items.append(ref)
            if identifier is not None:
                obj = cube(identifier, pitch=0, roll=-10 if identifier in tilted else 0)
                obj.pose.position.x = ref.pose.position.x
                obj.pose.position.y = ref.pose.position.y + manager._arena.precision_perception.slot_offset_y_m
                items.append(obj)
        result.best_apriltags_base = items
        return result

    def pick(goal):
        source = next(reference for reference, identifier in board.items() if identifier == goal.tag_id)
        board[source] = None
        operations.append(('pick', goal.tag_id))
        result = outcome(PickObject, ManipulationResult.LOCATION_GRIPPER)
        result.used_observed_detection = goal.use_observed_detection
        return result

    def place(goal):
        assert board[goal.reference_tag_id] is None
        identifier = manager._world_state.require_gripper_object()
        board[goal.reference_tag_id] = identifier
        if identifier == 1:
            tilted.add(identifier)
        operations.append(('place', identifier))
        return outcome(PlaceOnPrecisionTable, ManipulationResult.LOCATION_DESTINATION)

    def push(goal):
        operations.append(('push', goal.tag_id))
        if resolve_on_revisit and navs.count('PP_1') > 1:
            tilted.discard(goal.tag_id)
        result = outcome(CorrectPrecisionPlacement, ManipulationResult.LOCATION_DESTINATION)
        result.push_executed = True
        return result

    manager._vision_client.responder = scene
    manager._pick_client.responder = pick
    manager._place_precision_client = SimulatedActionClient(place)
    manager._correct_precision_client = SimulatedActionClient(push)
    manager._run_plan(NS(publish_feedback=lambda _: None), plan)

    assert board == final
    assert navs == ['PP_1', 'WS_1', 'PP_1'] + (['finish'] if resolve_on_revisit else [])
    assert operations.count(('place', 2)) == 1
    assert operations.count(('push', 2)) == 0
    assert operations.count(('push', 1)) == (3 if resolve_on_revisit else 4)
    assert operations.count(('place', 1)) == (3 if resolve_on_revisit else 4)
    assert bool(manager._precision_pending()) is (not resolve_on_revisit)
    assert bool(manager._mission_failures) is (not resolve_on_revisit)
    assert manager._world_state.snapshot() == (True, EMPTY, {'left': EMPTY, 'right': EMPTY})


def misaligned_cube():
    item = cube(pitch=0)
    item.pose.position.x = .06
    return item


def test_level_misaligned_cube_is_repicked_without_push():
    manager, step, events = manager_for_checks([misaligned_cube(), cube(pitch=0)])
    manager._verify_precision_placement(step, 7, 1.)
    assert [e[0] for e in events if e[0] in {'push', 'pick', 'replace'}] == [
        'pick', 'replace']
    assert not manager._precision_pending()
    assert manager._world_state.snapshot()[:2] == (True, EMPTY)


def test_tilt_wins_then_misalignment_after_push_causes_redeposit():
    tilted = misaligned_cube()
    tilted.pose.orientation = cube().pose.orientation
    tilted.pose.position.x = -.06  # Keep the low front; no base alignment before pushing.
    manager, step, events = manager_for_checks([
        tilted, misaligned_cube(), cube(pitch=0)])
    manager._verify_precision_placement(step, 7, 1.)
    actions = [e[0] for e in events if e[0] in {'push', 'pick', 'replace'}]
    assert actions == ['push', 'pick', 'replace']
    assert not manager._precision_pending()


@pytest.mark.parametrize('cycles', [1, 2, 3])
def test_persistent_misalignment_shares_cycle_budget_and_becomes_pending(cycles):
    manager, step, events = manager_for_checks([misaligned_cube()])
    manager._precision_placement_cycles = cycles
    manager._verify_precision_placement(step, 7, 1.)
    assert not manager._correct_precision_client.goals
    assert len(manager._pick_client.goals) == cycles - 1
    assert len(manager._place_precision_client.goals) == cycles - 1
    assert ('PP_1', 7) in manager._precision_pending()
    assert 'desalinhado' in manager._mission_failures[0][1]


def test_revisit_repicks_level_misaligned_cube_and_clears_pending():
    manager, step, events = manager_for_checks([misaligned_cube(), cube(pitch=0)])
    manager._defer_precision_placement(step, 'desalinhado')
    manager._verify_precision_placement(step, 7, 1., initial_place_done=False)
    assert len(manager._pick_client.goals) == len(manager._place_precision_client.goals) == 1
    assert not manager._precision_pending()
    assert not manager._mission_failures


@pytest.mark.parametrize('tilted', [False, True])
def test_missing_reference_never_bypasses_alignment_but_tilt_can_still_push(tilted):
    manager, step, events = manager_for_checks([cube() if tilted else cube(pitch=0)])
    original = manager._vision_client.responder
    def observe(goal):
        result = original(goal)
        result.best_apriltags_base = [tag for tag in result.best_apriltags_base if tag.id != 101]
        return result
    manager._vision_client.responder = observe
    manager._precision_placement_cycles = 1
    manager._verify_precision_placement(step, 7, 1.)
    assert len(manager._correct_precision_client.goals) == int(tilted)
    assert not manager._pick_client.goals
    assert ('PP_1', 7) in manager._precision_pending()


@pytest.mark.parametrize('tilted', [False, True])
def test_visible_cube_without_reference_is_repicked_with_tilt_treated_first(tilted):
    manager, step, events = manager_for_checks(
        [cube(), cube(pitch=0)] if tilted else [cube(pitch=0)])
    original = manager._vision_client.responder
    observations = 0
    def observe(goal):
        nonlocal observations
        observations += 1
        result = original(goal)
        # Reference becomes visible again during recovery/placement search.
        if observations <= (2 if tilted else 1):
            result.best_apriltags_base = [
                tag for tag in result.best_apriltags_base if tag.id != 101]
        return result
    manager._vision_client.responder = observe
    manager._verify_precision_placement(step, 7, 1.)
    actions = [event[0] for event in events if event[0] in {'push', 'pick', 'replace'}]
    assert actions == (['push'] if tilted else []) + ['pick', 'replace']
    assert not manager._precision_pending()
    assert not manager._mission_failures
    assert manager._world_state.snapshot()[:2] == (True, EMPTY)


def test_no_cube_and_no_reference_in_valid_scene_still_accepts_placement():
    manager, step, events = manager_for_checks([None])
    original = manager._vision_client.responder
    def observe(goal):
        result = original(goal)
        result.best_apriltags_base = []
        return result
    manager._vision_client.responder = observe
    manager._verify_precision_placement(step, 7, 1.)
    assert not manager._pick_client.goals
    assert not manager._correct_precision_client.goals
    assert not manager._precision_pending()
    assert not manager._mission_failures


@pytest.mark.parametrize('dx,dy,accepted', [(0., 0., True), (.02, 0., True),
                                          (.0201, 0., False), (.015, .015, False)])
def test_alignment_uses_own_xy_offsets_and_circle_independent_of_occupancy(dx, dy, accepted):
    item = cube(pitch=0)
    manager, step, _events = manager_for_checks([item])
    config = manager._arena.precision_perception
    manager._arena = replace(manager._arena, precision_perception=replace(
        config, slot_offset_x_m=10., slot_offset_y_m=10., occupancy_radius_m=10.,
        placement_offset_x_m=.01, placement_radius_m=.02))
    item.pose.position.x = .01 + dx
    item.pose.position.y += dy
    detection, geometry = manager._precision_observe_cube(7)
    assert manager._precision_placement_ok(step, detection, geometry) is accepted


@pytest.mark.parametrize('roll,pitch,yaw,repick', [
    (10, 0, 0, True), (-10, 0, 0, False), (0, 10, 0, False),
    (0, 10, -90, True), (0, 10, 90, False), (7, 5, 35, True),
])
def test_tilt_direction_selects_redeposit_or_push_without_pre_push_alignment(
        roll, pitch, yaw, repick):
    manager, step, events = manager_for_checks([
        cube(roll=roll, pitch=pitch, yaw=yaw), cube(pitch=0)])
    recover_pick = manager._recover_pick
    def recover(*args, **kwargs):
        assert not kwargs.get('alignment_only', False)
        return recover_pick(*args, **kwargs)
    manager._recover_pick = recover
    manager._verify_precision_placement(step, 7, 1.)
    actions = [event[0] for event in events if event[0] in {'push', 'pick', 'replace'}]
    assert actions == (['pick', 'replace'] if repick else ['push'])
    assert len(manager._correct_precision_client.goals) == int(not repick)
    assert len(manager._pick_client.goals) == len(manager._place_precision_client.goals) == int(repick)
    assert not manager._precision_pending()
    assert not manager._mission_failures
    assert manager._world_state.snapshot()[:2] == (True, EMPTY)


@pytest.mark.parametrize('cycles', [1, 2, 3])
@pytest.mark.parametrize('revisit', [False, True])
def test_persistent_front_high_uses_redeposit_budget_without_push(cycles, revisit):
    manager, step, events = manager_for_checks([cube(roll=10, pitch=0)])
    manager._precision_placement_cycles = cycles
    manager._verify_precision_placement(step, 7, 1., initial_place_done=not revisit)
    assert not manager._correct_precision_client.goals
    assert len(manager._pick_client.goals) == cycles - 1 + int(revisit)
    assert len(manager._place_precision_client.goals) == cycles - 1 + int(revisit)
    assert ('PP_1', 7) in manager._precision_pending()
    assert len(manager._mission_failures) == 1
    assert manager._world_state.snapshot()[:2] == (True, EMPTY)
