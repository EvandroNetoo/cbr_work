import math
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

from interfaces.action import PickObject, PrepareManipulator
from interfaces.msg import ManipulationFeedback
from manipulation.errors import ConfigurationError, PickRecoveryRequired
from manipulation.node import ManipulationServer
from manipulation.profiles import load_profiles
import pytest
from so_arm_101_moveit_config.movimento import FalhaDoMoveIt


def _server(position):
    server = ManipulationServer.__new__(ManipulationServer)
    package = Path(__file__).parents[1]
    server._profiles = load_profiles(
        package / 'config/profiles.yaml', package / 'config/cargo_slots.yaml')
    # Isolate arm tests from the robot's calibrated base distances.
    server._profiles = replace(server._profiles, pickup={
        **server._profiles.pickup,
        'shelf_front': replace(server._profiles.pickup['shelf_front'],
                               pre_grasp_base_retreat_m=0.0,
                               post_grasp_base_retreat_m=0.0),
    })
    events = []
    server._feedback = lambda *_args: None
    server._gripper = lambda state, *_args: events.append(('gripper', state))
    server._arm_state = lambda state, *_args: events.append(('state', state))
    server._transfer_state = lambda *_args: events.append(('transfer',))
    server._record_effect = lambda *_args: None
    server._analyze_for_operation = lambda *_args, **_kwargs: ([], [], None)
    server.get_parameter = lambda _name: SimpleNamespace(value=2.0)
    server._run = lambda _action, _handle, _name, operation, **_kwargs: operation()
    server._motion = SimpleNamespace(
        pose_da_april_tag=lambda *_args: (*position, 0.0),
        executar_objetivo=lambda group, constraints, *_args, **kwargs:
            events.append(('motion', constraints[0], kwargs)),
        mover_para_posicoes_das_juntas=lambda _group, joints, _description, **_kwargs:
            events.append(('state', 'pick_shelf_front_ready', joints)),
    )
    goal = PickObject.Goal()
    goal.tag_id = 1
    goal.profile = 'shelf_front'
    goal.alignment_tag_y_m = -0.22
    goal.alignment_tolerance_x_m = 0.01
    goal.alignment_tolerance_y_m = 0.005
    return server, goal, events


def test_front_pick_requests_alignment_attempt_before_target_motion():
    position = (0.0, -0.22, 0.14)
    server, goal, events = _server(position)
    phases = []
    server._feedback = lambda _handle, _action, phase, *_: phases.append(phase)
    with pytest.raises(PickRecoveryRequired) as captured:
        server._execute_pick(SimpleNamespace(request=goal))
    assert captured.value.recovery_reason == PickObject.Result.RECOVERY_ALIGNMENT_REQUIRED
    assert not any(event[0] == 'motion' for event in events)
    assert ('gripper', 'grip') not in events
    assert phases == [ManipulationFeedback.PREPARING, ManipulationFeedback.OBSERVING]


def test_front_alignment_then_pick_reports_approach_only_in_final_attempt():
    server, goal, events = _server((0.0, -0.22, 0.14))
    phases = []
    server._feedback = lambda _handle, _action, phase, *_: phases.append(phase)
    with pytest.raises(PickRecoveryRequired):
        server._execute_pick(SimpleNamespace(request=goal))
    assert phases == [ManipulationFeedback.PREPARING, ManipulationFeedback.OBSERVING]
    assert ('state', 'home') not in events
    assert ('gripper', 'grip') not in events

    # A base se alinha, e a nova tentativa confirma o cubo antes de preparar o braço.
    goal.alignment_completed = True
    server._execute_pick(SimpleNamespace(request=goal))
    assert phases == [
        ManipulationFeedback.PREPARING, ManipulationFeedback.OBSERVING,
        ManipulationFeedback.PREPARING, ManipulationFeedback.OBSERVING,
        ManipulationFeedback.APPROACHING, ManipulationFeedback.GRASPING,
        ManipulationFeedback.RETREATING,
    ]
    assert ('state', 'home') in events
    assert ('gripper', 'grip') in events


@pytest.mark.parametrize('cached', [False, True])
def test_front_pick_reports_target_before_home_and_low_pose_preparation(cached):
    server, goal, events = _server((0.0, -0.22, 0.14))
    goal.alignment_completed = True
    goal.use_observed_detection = cached
    if cached:
        goal.observed_detection.id = goal.tag_id
        goal.observed_detection.header.frame_id = 'arm_base_link'
        goal.observed_detection.pose.position.y = -0.22
        goal.observed_detection.pose.position.z = 0.14
        goal.observed_detection.pose.orientation.w = 1.0
    phases = []
    server._feedback = lambda _handle, _action, phase, *_: phases.append(phase)
    original_analyze = server._analyze_for_operation
    original_arm_state = server._arm_state
    original_ready = server._motion.mover_para_posicoes_das_juntas

    def analyze(*args, **kwargs):
        assert not cached
        assert phases[-1] == ManipulationFeedback.OBSERVING
        return original_analyze(*args, **kwargs)

    def arm_state(state, *args):
        if state == 'home' and ('gripper', 'grip') not in events:
            assert phases[-1] == ManipulationFeedback.APPROACHING
        original_arm_state(state, *args)

    def ready(*args, **kwargs):
        if ('gripper', 'grip') not in events:
            assert phases[-1] == ManipulationFeedback.APPROACHING
        original_ready(*args, **kwargs)

    server._analyze_for_operation = analyze
    server._arm_state = arm_state
    server._motion.mover_para_posicoes_das_juntas = ready
    server._execute_pick(SimpleNamespace(request=goal))
    assert phases == [ManipulationFeedback.PREPARING, ManipulationFeedback.OBSERVING,
                      ManipulationFeedback.APPROACHING, ManipulationFeedback.GRASPING,
                      ManipulationFeedback.RETREATING]


@pytest.mark.parametrize('position', [(0.0, -0.22, 0.14), (0.01, -0.28, 0.14), (0.08, -0.35, 0.14)])
@pytest.mark.parametrize('roll_deg', [0.0, 90.0])
@pytest.mark.parametrize('pitch_deg', [85.0, 90.0])
@pytest.mark.parametrize('tolerance_deg', [2.5, 5.0])
def test_front_pick_respects_roll_y_offset_and_returns_in_reverse_order(
    position, roll_deg, pitch_deg, tolerance_deg,
):
    server, goal, events = _server(position)
    profile = replace(server._profiles.pickup['shelf_front'],
                          link3_to_link4_deg=pitch_deg,
                          joint_tolerance_deg=tolerance_deg,
                          link4_to_link5_deg=roll_deg, grasp_y_offset_m=0.015)
    server._profiles = replace(server._profiles, pickup={
        **server._profiles.pickup, 'shelf_front': profile})
    goal.alignment_completed = True
    server._execute_pick(SimpleNamespace(request=goal))
    motions = [event for event in events if event[0] == 'motion']
    assert len(motions) == 1
    poses = [event[1].position_constraints[0].constraint_region.primitive_poses[0]
             for event in motions]
    assert [pose.position.y for pose in poses] == pytest.approx([
        position[1] + 0.015])
    assert [pose.position.z for pose in poses] == pytest.approx([0.119])
    ready_events = [event for event in events if event[:2] == ('state', 'pick_shelf_front_ready')]
    assert events.index(ready_events[0]) < events.index(motions[0])
    for event in ready_events:
        assert event[2]['link4_to_link5'] == pytest.approx(math.radians(roll_deg))
    states = [event[1] for event in events if event[0] == 'state']
    assert states == [profile.observation_state, 'home', 'pick_shelf_front_ready',
                      'pick_shelf_front_ready', 'home']
    assert events.index(motions[0]) < events.index(('gripper', 'grip'))
    for motion in motions:
        joint = motion[1].joint_constraints[0]
        assert len(motion[1].joint_constraints) == 2
        assert joint.joint_name == 'link3_to_link4'
        assert joint.position == pytest.approx(math.radians(pitch_deg))
        assert joint.tolerance_above == pytest.approx(math.radians(tolerance_deg))
        assert joint.tolerance_below == pytest.approx(math.radians(tolerance_deg))
        roll = motion[1].joint_constraints[1]
        assert roll.joint_name == 'link4_to_link5'
        assert roll.position == pytest.approx(math.radians(roll_deg))
        assert roll.tolerance_above == pytest.approx(math.radians(tolerance_deg))
        assert roll.tolerance_below == pytest.approx(math.radians(tolerance_deg))
        assert not motion[1].orientation_constraints
        assert not motion[2]
    closed_at = events.index(('gripper', 'grip'))
    assert events[closed_at + 1:] == [
        ready_events[1], ('state', 'home')]


def test_shelf_default_pose_is_known_to_moveit():
    server, _goal, _events = _server((0.0, -0.22, 0.14))
    server._validate_named_states(server._profiles)


@pytest.mark.parametrize('selected', ['', 'tabletop', 'shelf_front'])
def test_prepare_observation_uses_requested_pickup_profile(selected):
    server, _goal, events = _server((0.0, -0.22, 0.14))
    shelf = replace(server._profiles.pickup['shelf_front'], observation_state='observe_shelf')
    server._profiles = replace(server._profiles, pickup={
        **server._profiles.pickup, 'shelf_front': shelf})
    goal = PrepareManipulator.Goal()
    goal.mode = PrepareManipulator.Goal.OBSERVATION
    goal.profile = selected

    server._execute_prepare(SimpleNamespace(request=goal))

    expected = 'observe_shelf' if selected == 'shelf_front' else 'detect_apriltags'
    assert events == [('state', expected)]


def test_prepare_observation_prefers_explicit_state():
    server, _goal, events = _server((0.0, -0.22, 0.14))
    goal = PrepareManipulator.Goal()
    goal.mode = PrepareManipulator.Goal.OBSERVATION
    goal.profile = 'shelf_front'
    goal.observation_state = 'detect_apriltags'

    server._execute_prepare(SimpleNamespace(request=goal))

    assert events == [('state', 'detect_apriltags')]


def test_prepare_observation_rejects_unknown_explicit_state():
    server, _goal, _events = _server((0.0, -0.22, 0.14))
    goal = PrepareManipulator.Goal()
    goal.mode = PrepareManipulator.Goal.OBSERVATION
    goal.observation_state = 'does_not_exist'

    with pytest.raises(ConfigurationError, match='desconhecido'):
        server._execute_prepare(SimpleNamespace(request=goal))


@pytest.mark.parametrize('before, after', [(0.0, 0.0), (0.12, 0.0), (0.0, 0.08), (0.12, 0.08)])
def test_shelf_base_movements_surround_ready_and_pick(before, after):
    server, goal, events = _server((0.0, -0.22, 0.14))
    goal.alignment_completed = True
    profile = replace(server._profiles.pickup['shelf_front'],
                      pre_grasp_base_retreat_m=before, post_grasp_base_retreat_m=after,
                      base_linear_max_speed_m_s=0.023)
    server._profiles = replace(server._profiles, pickup={'shelf_front': profile})
    def move(_handle, distance, *, max_speed_m_s):
        assert max_speed_m_s == 0.023
        events.append(('base', distance))

    server._move_shelf_base = move
    server._execute_pick(SimpleNamespace(request=goal))
    sequence = [(e[0], e[1]) for e in events if e[0] in {'base', 'state', 'gripper'}]
    expected = [('gripper', 'open'), ('state', profile.observation_state)]
    if before:
        expected.append(('base', -before))
    expected += [('state', 'home'), ('state', 'pick_shelf_front_ready')]
    if before:
        expected.append(('base', before))
    expected += [('gripper', 'grip'), ('state', 'pick_shelf_front_ready')]
    if after:
        expected.append(('base', -after))
    expected.append(('state', 'home'))
    assert sequence == expected


def test_shelf_does_not_reuse_detection_when_preparation_fails_after_retreat():
    from manipulation.errors import MotionFailed

    server, goal, events = _server((0.0, -0.22, 0.14))
    goal.alignment_completed = True
    profile = replace(server._profiles.pickup['shelf_front'],
                      pre_grasp_base_retreat_m=0.1, attempts=2)
    server._profiles = replace(server._profiles, pickup={'shelf_front': profile})
    server._move_shelf_base = lambda _handle, distance, **_kwargs: events.append(('base', distance))

    def fail(*_args, **_kwargs):
        raise FalhaDoMoveIt('Falha na preparação', 99999)

    server._motion.mover_para_posicoes_das_juntas = fail
    with pytest.raises(MotionFailed, match='base recuada'):
        server._execute_pick(SimpleNamespace(request=goal))
    assert [e for e in events if e[0] == 'base'] == [('base', -0.1)]
    assert ('gripper', 'grip') not in events


@pytest.mark.parametrize('failure_at', ['ready', 'grasp'])
def test_front_pick_returns_home_before_requesting_moveit_recovery(failure_at):
    server, goal, events = _server((0.0, -0.32, 0.14))
    goal.alignment_completed = True

    def fail(*_args, **_kwargs):
        events.append(('failure', failure_at))
        raise FalhaDoMoveIt('MoveIt falhou com código 99999.', 99999)

    if failure_at == 'ready':
        server._motion.mover_para_posicoes_das_juntas = fail
    else:
        server._motion.executar_objetivo = fail

    with pytest.raises(PickRecoveryRequired) as captured:
        server._execute_pick(SimpleNamespace(request=goal))

    assert captured.value.recovery_reason == PickObject.Result.RECOVERY_MOVEIT_UNREACHABLE
    assert captured.value.moveit_error_code == 99999
    assert events[events.index(('failure', failure_at)) + 1:] == [('state', 'home')]
    assert ('gripper', 'grip') not in events


def test_front_pick_blocks_recovery_when_return_home_fails():
    server, goal, events = _server((0.0, -0.32, 0.14))
    goal.alignment_completed = True

    def fail_grasp(*_args, **_kwargs):
        events.append(('failure', 'grasp'))
        raise FalhaDoMoveIt('MoveIt falhou com código 99999.', 99999)

    original_arm_state = server._arm_state

    def arm_state(state, *args):
        original_arm_state(state, *args)
        if state == 'home' and ('failure', 'grasp') in events:
            raise FalhaDoMoveIt('Retorno a home falhou.', 99999)

    server._motion.executar_objetivo = fail_grasp
    server._arm_state = arm_state

    with pytest.raises(FalhaDoMoveIt, match='Retorno a home falhou'):
        server._execute_pick(SimpleNamespace(request=goal))

    assert events[events.index(('failure', 'grasp')) + 1:] == [('state', 'home')]


@pytest.mark.parametrize('wiggle', [False, True])
def test_front_pp_release_uses_own_posture_and_returns_to_observation_without_base_retreat(wiggle):
    from interfaces.action import PlaceOnPrecisionTable
    from interfaces.msg import ManipulationResult
    from so_arm_101_moveit_config.restricoes import criar_pose

    server, _, events = _server((0.0, -0.22, 0.14))
    profile = server._profiles.placements['precision_table_front']
    profile = replace(profile, link3_to_link4_deg=75., link4_to_link5_deg=20.,
                      joint_tolerance_deg=4.,
                      base_wiggle=replace(profile.base_wiggle, enabled=wiggle))
    server._move_shelf_base = lambda *_args, **_kwargs: pytest.fail('Não deve recuar a base')
    server._wiggle_before_precision_release = lambda *_: events.append(('wiggle',))
    target = criar_pose(0.01, -0.22, 0.02, 30.0)
    _, location, pose = server._release_front_at_pose(
        SimpleNamespace(), PlaceOnPrecisionTable, target, profile, 'PP')

    assert location == ManipulationResult.LOCATION_DESTINATION
    assert pose == target  # Offsets already come from the independent PP profile.
    motion, = [e for e in events if e[0] == 'motion']
    joints = motion[1].joint_constraints
    assert [j.joint_name for j in joints] == ['link3_to_link4', 'link4_to_link5']
    assert [j.position for j in joints] == pytest.approx([math.radians(75.), math.radians(20.)])
    assert all(j.tolerance_above == pytest.approx(math.radians(4.)) for j in joints)
    assert not motion[1].orientation_constraints
    opened = events.index(('gripper', 'open'))
    assert events.index(motion) < opened
    assert ('gripper', 'grip') not in events
    assert events[opened + 1][1] == profile.named_state
    assert events[-1] == ('transfer',)
    assert (('wiggle',) in events) == wiggle
    if wiggle:
        assert events.index(motion) < events.index(('wiggle',)) < opened
    assert server._effect_placed_pose == pose
