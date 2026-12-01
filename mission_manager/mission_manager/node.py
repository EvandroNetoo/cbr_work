"""ROS 2 action server that executes validated visits with perception-ranked tasks."""

from __future__ import annotations

import copy
from collections import deque
import json
from concurrent.futures import ThreadPoolExecutor, wait
from contextlib import contextmanager
from dataclasses import replace
import math
import random
from pathlib import Path
import threading
import time
from types import SimpleNamespace
from typing import Any, Callable

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from interfaces.action import (
    AnalyzeScene,
    CorrectPrecisionPlacement,
    ExecuteMission,
    FollowWall,
    PickObject,
    PlaceInContainer,
    PlaceOnShelf,
    PlaceOnTable,
    PlaceOnPrecisionTable,
    PrepareManipulator,
    RetrieveObject,
    StackObject,
    StoreObject,
)
from interfaces.msg import (
    CargoSlotState, ManipulationFeedback, ManipulationResult, ManipulationState,
    SceneObservation,
)
from manipulation.base_linear import run_base_linear
from manipulation.errors import MotionFailed
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from rcl_interfaces.srv import GetParameters
from std_srvs.srv import SetBool, Trigger
from std_msgs.msg import Bool, String

from .errors import ActionUncertain, ConfigurationError, DestinationUnavailable, MissionCanceled, RetrieveFailed, StateConflict, StepFailed, TaskNotFound, PrecisionSlotOccupied
from .loaders import load_arena, load_plan, PLAN_ID_PATTERN, validate_plan
from .models import (
    Arena,
    ContainerObservation,
    DepartureConfig,
    DeliveryOutcome,
    PickupRecoveryConfig,
    Plan,
    ServiceArea,
    SlotMovement,
    Step,
    TableObservation,
    TagObservation,
)
from .world_state import EMPTY, WorldState
from .scheduler import Scheduler
from .precision_runtime import PrecisionRuntime
from .live_operations import LiveOperations


class MissionManager(PrecisionRuntime, Node):
    """Own one mission at a time and compose existing semantic action servers."""

    def __init__(self) -> None:
        super().__init__('mission_manager')
        if (
            not hasattr(PickObject.Result(), 'observed_detections')
            or not hasattr(PickObject.Result(), 'scene_observation')
            or not hasattr(PickObject.Goal(), 'alignment_completed')
            or not hasattr(PlaceOnPrecisionTable.Goal(), 'require_empty_slot')
            or not hasattr(PlaceOnPrecisionTable.Goal(), 'use_front_place')
            or not hasattr(PickObject.Goal(), 'use_observed_detection')
            or not hasattr(PickObject.Result(), 'used_observed_detection')
            or not hasattr(PickObject.Result, 'RECOVERY_ALIGNMENT_REQUIRED')
            or not hasattr(StackObject.Goal(), 'require_alignment')
            or not hasattr(AnalyzeScene.Goal(), 'apriltag_max_depth_m')
            or not hasattr(PickObject.Goal(), 'apriltag_max_depth_m')
            or not hasattr(StackObject.Goal(), 'apriltag_max_depth_m')
            or not hasattr(PlaceOnTable.Goal(), 'apriltag_max_depth_m')
            or not hasattr(PlaceOnPrecisionTable.Goal(), 'apriltag_max_depth_m')
            or not hasattr(StackObject.Result, 'RECOVERY_ALIGNMENT_REQUIRED')
            or not hasattr(PrepareManipulator.Goal(), 'gripper_loaded')
            or not hasattr(PrepareManipulator.Goal(), 'profile')
            or not hasattr(PrepareManipulator.Goal(), 'observation_state')
            or not hasattr(PickObject.Goal(), 'observation_state')
            or not hasattr(PlaceOnTable.Goal(), 'observation_state')
            or not hasattr(PlaceInContainer.Goal(), 'observation_state')
            or not hasattr(StackObject.Goal(), 'observation_state')
            or not hasattr(PlaceOnPrecisionTable.Goal(), 'observation_state')
            or not hasattr(PlaceOnTable.Goal(), 'use_fallback_pose')
            or not hasattr(PlaceOnTable.Goal(), 'left_wall_distance_m')
            or not hasattr(FollowWall.Result(), 'final_left_wall_distance_m')
            or not hasattr(FollowWall.Goal(), 'alignment_error_ignore_duration')
            or not hasattr(ExecuteMission.Goal(), 'start_pose')
        ):
            raise ConfigurationError(
                'As interfaces instaladas estão desatualizadas; '
                'recompile interfaces antes de iniciar o mission_manager.'
            )
        share = Path(get_package_share_directory('mission_manager'))
        defaults = {
            'arena_file': str(share / 'config' / 'arena.yaml'),
            'plans_directory': str(share / 'config' / 'plans'),
            'execute_action': '/mission/execute',
            'mission_active_topic': '/mission/active',
            'navigation_target_topic': '/mission/navigation_target',
            'initial_pose_topic': '/initialpose',
            'start_pose_wait_s': 3.0,
            'odometry_topic': '/odom',
            'base_motion.cmd_vel_topic': '/cmd_vel',
            'base_motion.command_frame': 'base_footprint',
            'state_topic': '/mission/state',
            'state_frame_id': 'arm_base_link',
            'cargo_slot_ids': ['left', 'right'],
            'navigate_action': '/navigate_to_pose',
            'clear_local_costmap_service': '/local_costmap/clear_entirely_local_costmap',
            'clear_global_costmap_service': '/global_costmap/clear_entirely_global_costmap',
            'wall_control_action': '/vl53/follow_wall',
            'follow_wall.max_alignment_error_mm': 100,
            'follow_wall.alignment_error_ignore_sec': 2.0,
            'follow_wall.alignment_recovery_distance_mm': 100,
            'follow_wall.minimum_lateral_clearance_mm': 10,
            'deposit_lateral_retreat.threshold_mm': 100,
            'deposit_lateral_retreat.distance_mm': 50,
            'vision_action': '/vision/analyze_scene',
            'apriltag_table_distance_margin_cm': 20.0,
            'prepare_action': '/manipulation/prepare',
            'pick_action': '/manipulation/pick',
            'store_action': '/manipulation/store',
            'retrieve_action': '/manipulation/retrieve',
            'place_on_table_action': '/manipulation/place_on_table',
            'place_in_container_action': '/manipulation/place_in_container',
            'stack_action': '/manipulation/stack',
            'place_on_precision_table_action': '/manipulation/place_on_precision_table',
            'correct_precision_placement_action': '/manipulation/correct_precision_placement',
            'place_on_shelf_action': '/manipulation/place_on_shelf',
            'server_timeout_s': 10.0,
            'navigation_timeout_s': 120.0,
            'navigation_pose_recovery_wait_s': 2.0,
            'navigation_pose_recovery_radius_m': 0.5,
            'manipulation_timeout_s': 120.0,
            'operation_max_attempts': 2,
            'retrieve_max_attempts': 2,
            'mission_recovery_rounds': 1,
            'precision_placement.max_cycles': 2,
            'stack_first_placement.max_distance_xy_m': 0.05,
            'stack_first_placement.max_retries': 2,
            'camera_capture_service': '/camera/set_capture',
            'vision_led_hold_off_service': '/vision/hold_led_off',
            'vision_led_service': '/base_hardware/set_vision_led',
            'vision_resource_timeout_s': 5.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self._operation_max_attempts = self._nonnegative_integer_parameter('operation_max_attempts')
        if self._operation_max_attempts < 1:
            raise ConfigurationError('operation_max_attempts deve ser pelo menos 1.')
        self._retrieve_max_attempts = self._nonnegative_integer_parameter('retrieve_max_attempts')
        if self._retrieve_max_attempts < 1:
            raise ConfigurationError('retrieve_max_attempts deve ser pelo menos 1.')

        self._mission_recovery_rounds = self._nonnegative_integer_parameter(
            'mission_recovery_rounds')
        self._precision_placement_cycles = self._nonnegative_integer_parameter(
            'precision_placement.max_cycles')
        if self._precision_placement_cycles < 1:
            raise ConfigurationError('precision_placement.max_cycles deve ser pelo menos 1.')
        self._stack_first_max_distance = float(
            self.get_parameter('stack_first_placement.max_distance_xy_m').value)
        if not math.isfinite(self._stack_first_max_distance) or self._stack_first_max_distance <= 0:
            raise ConfigurationError('stack_first_placement.max_distance_xy_m deve ser positivo e finito.')
        self._stack_first_max_retries = self._nonnegative_integer_parameter(
            'stack_first_placement.max_retries')
        self._navigation_pose_recovery_wait_s = (
            self._nonnegative_float_parameter(
                'navigation_pose_recovery_wait_s'))
        self._navigation_pose_recovery_radius_m = (
            self._nonnegative_float_parameter(
                'navigation_pose_recovery_radius_m'))
        self._apriltag_table_distance_margin_cm = (
            self._nonnegative_float_parameter(
                'apriltag_table_distance_margin_cm'))

        self._wall_max_alignment_error_mm = (
            self._nonnegative_integer_parameter(
                'follow_wall.max_alignment_error_mm'))
        self._wall_alignment_error_ignore_sec = (
            self._nonnegative_float_parameter(
                'follow_wall.alignment_error_ignore_sec'))
        self._wall_alignment_recovery_distance_mm = (
            self._nonnegative_integer_parameter(
                'follow_wall.alignment_recovery_distance_mm'))
        self._wall_minimum_lateral_clearance_mm = (
            self._nonnegative_integer_parameter(
                'follow_wall.minimum_lateral_clearance_mm'))
        self._deposit_lateral_retreat_threshold_mm = (
            self._nonnegative_integer_parameter(
                'deposit_lateral_retreat.threshold_mm'))
        self._deposit_lateral_retreat_distance_mm = (
            self._nonnegative_integer_parameter(
                'deposit_lateral_retreat.distance_mm'))
        if (
            self._wall_alignment_recovery_distance_mm > 0
            and self._wall_max_alignment_error_mm == 0
        ):
            raise ConfigurationError(
                'follow_wall.alignment_recovery_distance_mm requer '
                'follow_wall.max_alignment_error_mm positivo.')

        self._callback_group = ReentrantCallbackGroup()
        self._cancel_event = threading.Event()
        self._lock = threading.RLock()
        self._busy = False
        self._mission_goal_handle = None
        self._status = 'idle'
        self._last_goal_id = None
        self._last_plan_id = None
        self._active_world_operation = ''
        self._live_operations = LiveOperations()
        self._current_step_index = 0
        self._current_location = 'start'
        self._stack_alignment = None
        self._last_stack_placement = None
        self._current_wall_distance_mm: float | None = None
        self._current_lateral_position_mm = 0.0
        self._last_follow_wall_result: FollowWall.Result | None = None
        self._last_lateral_travel_direction = 0
        self._tag_observations: dict[tuple[str, int], TagObservation] = {}
        self._pp_reference_observations = {}
        self._pp_reference_views = {}
        self._last_pp_scene = None
        self._placed_tag_viewpoints: dict[tuple[str, int], tuple[int, float]] = {}
        self._container_observations: dict[
            tuple[str, int], ContainerObservation
        ] = {}
        self._container_search_positions: dict[str, set[int]] = {}
        self._visited_search_positions: dict[str, set[int]] = {}
        self._blocked_search_positions: dict[str, set[int]] = {}
        self._last_wall_control_protection_stop = False
        self._last_search_protection_limit = None
        self._last_table_observation: TableObservation | None = None
        self._scene_observations: dict[tuple[str, int, int, bool], TableObservation] = {}
        self._direct_pick_observation: TableObservation | None = None
        self._active_children = {}
        self._departure_completed_for = None
        self._last_departed_service_area = None
        self._odometry_position_xy: tuple[float, float] | None = None
        self._odometry_pose_sample: tuple[float, float, float, float] | None = None
        self._map_pose_history = deque(maxlen=600)
        self._map_history_odometry = None
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._arena: Arena | None = None
        self._service_area_vision_active = False

        slot_ids = [
            str(value) for value in self.get_parameter('cargo_slot_ids').value
        ]
        try:
            self._world_state = WorldState(slot_ids)
        except ValueError as error:
            raise ConfigurationError(str(error)) from error

        state_qos = QoSProfile(depth=1)
        state_qos.reliability = ReliabilityPolicy.RELIABLE
        state_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._state_publisher = self.create_publisher(
            ManipulationState,
            str(self.get_parameter('state_topic').value),
            state_qos,
        )
        self._initial_pose_publisher = self.create_publisher(
            PoseWithCovarianceStamped,
            str(self.get_parameter('initial_pose_topic').value), 1)
        self._base_command_frame = str(self.get_parameter('base_motion.command_frame').value)
        self._base_velocity_publisher = self.create_publisher(
            TwistStamped, str(self.get_parameter('base_motion.cmd_vel_topic').value), 1)
        self._odometry_subscription = self.create_subscription(
            Odometry,
            str(self.get_parameter('odometry_topic').value),
            self._on_odometry,
            1,
        )
        self._map_pose_timer = self.create_timer(0.2, self._record_navigation_pose)
        self._mission_active_publisher = self.create_publisher(
            Bool, str(self.get_parameter('mission_active_topic').value), state_qos)
        self._navigation_target_publisher = self.create_publisher(
            String, str(self.get_parameter('navigation_target_topic').value), state_qos)
        self._pick_target_publisher = self.create_publisher(
            String, '/mission/pick_target', state_qos)
        self._publish_pick_target('')
        self._publish_navigation_target('')
        self._publish_mission_active(False)

        def client(action_type, parameter_name):
            return ActionClient(
                self,
                action_type,
                str(self.get_parameter(parameter_name).value),
                callback_group=self._callback_group,
            )

        self._camera_capture_client = self.create_client(
            SetBool, str(self.get_parameter('camera_capture_service').value),
            callback_group=self._callback_group)
        self._vision_led_hold_off_client = self.create_client(
            SetBool, str(self.get_parameter('vision_led_hold_off_service').value),
            callback_group=self._callback_group)
        self._vision_led_client = self.create_client(
            SetBool, str(self.get_parameter('vision_led_service').value),
            callback_group=self._callback_group)
        self._navigate_client = client(NavigateToPose, 'navigate_action')
        self._clear_costmap_clients = [
            self.create_client(
                ClearEntireCostmap, str(self.get_parameter(parameter).value),
                callback_group=self._callback_group)
            for parameter in ('clear_local_costmap_service', 'clear_global_costmap_service')
        ]
        self._wall_control_client = client(FollowWall, 'wall_control_action')
        self._vision_client = client(AnalyzeScene, 'vision_action')
        self._prepare_client = client(PrepareManipulator, 'prepare_action')
        self._pick_client = client(PickObject, 'pick_action')
        self._store_client = client(StoreObject, 'store_action')
        self._retrieve_client = client(RetrieveObject, 'retrieve_action')
        self._place_table_client = client(PlaceOnTable, 'place_on_table_action')
        self._place_container_client = client(
            PlaceInContainer, 'place_in_container_action'
        )
        self._stack_client = client(StackObject, 'stack_action')
        self._place_precision_client = client(PlaceOnPrecisionTable, 'place_on_precision_table_action')
        self._correct_precision_client = client(CorrectPrecisionPlacement, 'correct_precision_placement_action')
        self._manipulation_parameters_client = self.create_client(
            GetParameters, 'manipulation_server/get_parameters',
            callback_group=self._callback_group)
        self._place_shelf_client = client(PlaceOnShelf, 'place_on_shelf_action')

        self._server = ActionServer(
            self,
            ExecuteMission,
            str(self.get_parameter('execute_action').value),
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            execute_callback=self._execute_callback,
            result_timeout=3600,
            callback_group=self._callback_group,
        )
        self._status_service = self.create_service(
            Trigger, '/mission/get_status', self._get_status,
            callback_group=self._callback_group)
        self._motion_recovering = threading.Event()
        self._operation_recovery_publisher = self.create_publisher(
            String, '/mission/recovery', state_qos)
        self._operation_recovery_publisher.publish(String(data=''))
        self._recovery_subscription = self.create_subscription(
            String, '/manipulation/motion_recovery', self._on_motion_recovery,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=self._callback_group)
        self._publish_world_state()
        self.get_logger().info(
            'Mission manager pronto; estado do mundo, arena e planos sob gestão.'
        )

    def _on_motion_recovery(self, message):
        if message.data:
            self._motion_recovering.set()
        else:
            self._motion_recovering.clear()

    def _get_status(self, request, response):
        """Read-only snapshot; reconnecting clients never submit another goal."""
        del request
        with self._lock:
            handle = self._mission_goal_handle
            response.success = True
            response.message = json.dumps({
                'status': self._status,
                'busy': self._busy,
                'current_step_index': self._current_step_index,
                'completed_steps': getattr(self, '_completed_steps', 0),
                'goal_id': bytes(handle.goal_id.uuid).hex() if handle else self._last_goal_id,
                'plan_id': self._last_plan_id,
                'motion_recovering': getattr(self, '_motion_recovering', threading.Event()).is_set(),
            })
        return response

    def _publish_navigation_target(self, target: str) -> None:
        publisher = getattr(self, '_navigation_target_publisher', None)
        if publisher is not None:
            try:
                publisher.publish(String(data=target))
            except Exception as error:
                self.get_logger().warning(f'Falha ao publicar destino no OLED: {error}')

    def _publish_pick_target(self, target: str) -> None:
        publisher = getattr(self, '_pick_target_publisher', None)
        if publisher is not None:
            try:
                publisher.publish(String(data=target))
            except Exception as error:
                self.get_logger().warning(f'Falha ao publicar ID de coleta no OLED: {error}')

    def _publish_mission_active(self, active: bool) -> None:
        publisher = getattr(self, '_mission_active_publisher', None)
        if publisher is not None:
            publisher.publish(Bool(data=active))

    def _state_message(self) -> ManipulationState:
        known, gripper, slots = self._world_state.snapshot()
        message = ManipulationState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = str(
            self.get_parameter('state_frame_id').value
        )
        message.state_known = known
        message.gripper_object_id = gripper
        message.active_operation = self._live_operation_tracker().current()
        for slot_id in sorted(slots):
            slot = CargoSlotState()
            slot.slot_id = slot_id
            slot.object_id = slots[slot_id]
            message.cargo_slots.append(slot)
        return message

    def _publish_world_state(self) -> None:
        try:
            self._state_publisher.publish(self._state_message())
        except Exception as error:
            self.get_logger().error(f'Falha ao publicar estado da carga: {error}')

    def _goal_callback(self, goal_request: ExecuteMission.Goal) -> GoalResponse:
        # ROS goal rejection has no message field. Return validation errors in
        # the action result so standard clients (including ros2 CLI) display them.
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle: Any) -> CancelResponse:
        with self._lock:
            if goal_handle is getattr(self, '_mission_goal_handle', None):
                self._cancel_event.set()
                self._cancel_active_child()
        return CancelResponse.ACCEPT

    def _cancel_active_child(self) -> None:
        with self._lock:
            children = tuple(self._active_children.values())
        for child in children:
            try:
                child.cancel_goal_async()
            except Exception as error:
                self.get_logger().error(f'Falha ao cancelar action filha: {error}')

    def _check_canceled(self) -> None:
        if self._cancel_event.is_set():
            self._cancel_active_child()
            raise MissionCanceled('Missão cancelada pelo cliente.')

    def _wait_future(
        self,
        future: Any,
        timeout_s: float,
        *,
        check_cancel: bool = True,
    ) -> Any:
        completed = threading.Event()
        future.add_done_callback(lambda _future: completed.set())
        deadline = time.monotonic() + timeout_s
        while not future.done():
            if check_cancel:
                self._check_canceled()
            now = time.monotonic()
            remaining = deadline - now
            if remaining <= 0.0:
                raise TimeoutError('Operação ROS excedeu o tempo limite.')
            completed.wait(min(0.05, remaining))
        if future.exception() is not None:
            raise future.exception()
        return future.result()

    def _server_timeout(self) -> float:
        value = float(self.get_parameter('server_timeout_s').value)
        if not math.isfinite(value) or value <= 0.0:
            raise ConfigurationError('server_timeout_s deve ser positivo.')
        return value

    def _nonnegative_integer_parameter(self, name: str) -> int:
        value = self.get_parameter(name).value
        if isinstance(value, bool) or not isinstance(value, int) or value < 0:
            raise ConfigurationError(
                f'{name} deve ser um inteiro nao negativo.')
        return int(value)

    def _nonnegative_float_parameter(self, name: str) -> float:
        raw = self.get_parameter(name).value
        if isinstance(raw, bool) or not isinstance(raw, (int, float)):
            raise ConfigurationError(f'{name} deve ser nao negativo.')
        value = float(raw)
        if not math.isfinite(value) or value < 0.0:
            raise ConfigurationError(f'{name} deve ser nao negativo.')
        return value

    def _live_operation_tracker(self):
        tracker = getattr(self, '_live_operations', None)
        if tracker is None:
            # Também funciona em executores de teste construídos sem __init__.
            tracker = self.__dict__.setdefault('_live_operations', LiveOperations())
        return tracker

    def _operation_for_goal(self, goal):
        for action, operation in (
            (NavigateToPose, 'navigate'),
            (AnalyzeScene, 'analyze_scene'),
            (PickObject, 'pick'), (StoreObject, 'store'), (RetrieveObject, 'retrieve'),
            (PlaceOnTable, 'place_on_table'), (PlaceInContainer, 'place_in_container'),
            (PlaceOnShelf, 'place_on_shelf'), (PlaceOnPrecisionTable, 'place_on_precision_table'),
            (CorrectPrecisionPlacement, 'correct_precision_placement'),
            (StackObject, 'stack'),
        ):
            if isinstance(goal, action.Goal):
                if operation == 'navigate' and getattr(self, '_active_world_operation', '') == 'finish':
                    return 'finish'
                return operation
        return None

    def _call_action(
        self, client, goal, description, timeout_s, validate_result=None, *,
        allow_unsuccessful_status=False, accept_unsuccessful_result=None,
        on_goal_accepted=None, on_goal_dispatched=None, feedback_callback=None,
    ):
        operation = self._operation_for_goal(goal)
        if operation == 'pick':
            self._publish_pick_target(str(goal.tag_id))
        tracker = self._live_operation_tracker()
        token = tracker.pending(operation) if operation is not None else None
        has_manipulation_feedback = operation not in (None, 'navigate', 'finish', 'analyze_scene')
        show_on_dispatch = not has_manipulation_feedback or operation in tracker.DECISION_OPERATIONS
        # A localização para alinhar a base não executa a coleta nem o depósito.
        alignment_only = (
            isinstance(goal, (StackObject.Goal, PlaceOnPrecisionTable.Goal))
            and goal.require_alignment
        ) or (
            isinstance(goal, PickObject.Goal)
            and goal.profile == 'shelf_front' and not goal.alignment_completed
        )

        def dispatched():
            if on_goal_dispatched is not None:
                on_goal_dispatched()
            if token is not None and show_on_dispatch and tracker.dispatched(token):
                self._publish_world_state()

        def feedback(message):
            phase = getattr(getattr(getattr(message, 'feedback', None), 'status', None), 'phase', None)
            visible = None
            if phase == ManipulationFeedback.OBSERVING:
                visible = 'analyze_scene'
            elif phase in (ManipulationFeedback.APPROACHING, ManipulationFeedback.GRASPING,
                           ManipulationFeedback.RETREATING, ManipulationFeedback.RELEASING):
                visible = 'analyze_scene' if alignment_only else operation
            if token is not None and tracker.feedback(token, visible):
                self._publish_world_state()
            if feedback_callback is not None:
                feedback_callback(message)

        try:
            return self._call_action_impl(
                client, goal, description, timeout_s, validate_result,
                allow_unsuccessful_status=allow_unsuccessful_status,
                accept_unsuccessful_result=accept_unsuccessful_result,
                on_goal_accepted=on_goal_accepted, on_goal_dispatched=dispatched,
                feedback_callback=feedback if has_manipulation_feedback else feedback_callback,
            )
        finally:
            if token is not None:
                tracker.finished(token)

    def _call_action_impl(
        self,
        client: ActionClient,
        goal: Any,
        description: str,
        timeout_s: float,
        validate_result: Callable[[Any], str | None] | None = None,
        *,
        allow_unsuccessful_status: bool = False,
        accept_unsuccessful_result: Callable[[Any], bool] | None = None,
        on_goal_accepted: Callable[[], None] | None = None,
        on_goal_dispatched: Callable[[], None] | None = None,
        feedback_callback: Callable[[Any], None] | None = None,
    ) -> Any:
        self._check_canceled()
        if not math.isfinite(timeout_s) or timeout_s <= 0.0:
            raise ConfigurationError(f'Timeout inválido para {description}.')
        if not client.wait_for_server(timeout_sec=self._server_timeout()):
            raise StepFailed(f'Servidor indisponível: {description}.')
        child = None
        send_future = None
        result_received = False
        try:
            self._check_canceled()
            send_future = (
                client.send_goal_async(goal, feedback_callback=feedback_callback)
                if feedback_callback is not None else client.send_goal_async(goal)
            )
            if on_goal_dispatched is not None:
                on_goal_dispatched()
            child = self._wait_future(
                send_future, self._server_timeout(), check_cancel=False
            )
            if child is None:
                raise ActionUncertain(f'Sem confirmação de aceitação: {description}.')
            if not child.accepted:
                raise StepFailed(f'Goal rejeitado: {description}.')
            with self._lock:
                self._active_children[id(child)] = child
            if on_goal_accepted is not None:
                on_goal_accepted()
            self._check_canceled()
            result_wrapper = self._wait_future(
                child.get_result_async(), timeout_s
            )
            result_received = True
            self._check_canceled()
        except MissionCanceled:
            raise
        except StepFailed:
            raise
        except TimeoutError as error:
            raise ActionUncertain(
                f'Timeout durante {description}; término da ação não confirmado.') from error
        except Exception as error:
            error_type = ActionUncertain if send_future is not None else StepFailed
            raise error_type(f'Falha de comunicação em {description}: {error}') from error
        finally:
            # Cancel even if acceptance arrives after the communication timeout.
            if child is None and send_future is not None:
                def cancel_late_goal(future):
                    try:
                        if future.exception() is None:
                            late_child = future.result()
                            if late_child is not None and late_child.accepted:
                                late_child.cancel_goal_async()
                    except Exception as error:
                        self.get_logger().error(f'Falha ao cancelar goal tardio: {error}')
                try:
                    send_future.add_done_callback(cancel_late_goal)
                except Exception as error:
                    self.get_logger().error(f'Falha ao registrar cancelamento tardio: {error}')
            if child is not None and child.accepted:
                if not result_received:
                    try:
                        child.cancel_goal_async()
                    except Exception as error:
                        self.get_logger().error(f'Falha ao solicitar cancelamento de {description}: {error}')
                with self._lock:
                    self._active_children.pop(id(child), None)
        if result_wrapper is None:
            raise StepFailed(f'{description} falhou sem resultado.')
        result = result_wrapper.result
        self._validate_action_status(
            result_wrapper.status,
            result,
            description,
            allow_unsuccessful_status=allow_unsuccessful_status,
            accept_unsuccessful_result=accept_unsuccessful_result,
        )
        if validate_result is not None:
            failure = validate_result(result)
            if failure:
                raise StepFailed(f'{description} falhou: {failure}')
        return result

    @staticmethod
    def _validate_action_status(
        status: int,
        result: Any,
        description: str,
        *,
        allow_unsuccessful_status: bool,
        accept_unsuccessful_result: Callable[[Any], bool] | None = None,
    ) -> None:
        if status == GoalStatus.STATUS_SUCCEEDED:
            return
        if allow_unsuccessful_status:
            outcome = getattr(result, 'outcome', None)
            if (
                outcome is not None
                and int(outcome.code) != int(outcome.SUCCESS)
            ):
                return
        if (
            accept_unsuccessful_result is not None
            and accept_unsuccessful_result(result)
        ):
            return
        raise StepFailed(f'{description} falhou com estado {status}.')

    @staticmethod
    def _manipulation_failure(result: Any) -> str | None:
        if result.outcome.code == result.outcome.SUCCESS:
            return None
        return result.outcome.message or f'código {result.outcome.code}'

    def _mark_world_unknown(self) -> None:
        self._world_state.mark_unknown()
        self._publish_world_state()

    def _reconcile_manipulation_result(
        self,
        operation: str,
        tag_id: int,
        slot_id: str,
        result: Any,
    ) -> None:
        """Apply a reported effect, optimistically committing ambiguous transfers."""
        outcome = result.outcome
        expected_locations = {
            'pick': ManipulationResult.LOCATION_GRIPPER,
            'store': ManipulationResult.LOCATION_CARGO,
            'retrieve': ManipulationResult.LOCATION_GRIPPER,
            'place': ManipulationResult.LOCATION_DESTINATION,
        }
        expected = expected_locations[operation]
        location = int(outcome.final_object_location)
        if not bool(outcome.effect_known):
            self._optimistic_warning(
                f'{operation} retornou efeito incerto; presumindo a '
                'transferência no ponto de commit para manter a missão ativa.'
            )
            location = expected
            outcome.effect_known = True
            outcome.final_object_location = expected
        effect_reported = location == expected
        success = int(outcome.code) == int(ManipulationResult.SUCCESS)
        if success and not effect_reported:
            self._optimistic_warning(
                f'Action de {operation} declarou sucesso sem o efeito esperado; '
                'presumindo a transferência no ponto de commit.'
            )
            effect_reported = True
            outcome.effect_known = True
            outcome.final_object_location = expected
        if not effect_reported:
            unchanged_locations = {
                'pick': ManipulationResult.LOCATION_SOURCE,
                'store': ManipulationResult.LOCATION_GRIPPER,
                'retrieve': ManipulationResult.LOCATION_CARGO,
                'place': ManipulationResult.LOCATION_GRIPPER,
            }
            if location == unchanged_locations[operation]:
                known, held, cargo = self._world_state.snapshot()
                unchanged = (held == tag_id if operation in {'store', 'place'} else
                             cargo.get(slot_id) == tag_id if operation == 'retrieve' else
                             held == EMPTY)
                if known and unchanged:
                    return
                return
            return

        if operation == 'pick':
            self._world_state.commit_pick(tag_id, getattr(self, '_current_location', None))
        elif operation == 'store':
            self._world_state.commit_store(tag_id, slot_id)
        elif operation == 'retrieve':
            self._world_state.commit_retrieve(tag_id, slot_id)
        else:
            self._world_state.commit_place()
        self._publish_world_state()

    def _call_manipulation_action(
        self,
        client: ActionClient,
        goal: Any,
        description: str,
        timeout_s: float,
        operation: str,
        tag_id: int,
        slot_id: str = '',
        *,
        feedback_callback: Callable[[Any], None] | None = None,
    ) -> Any:
        """Call a physical action using feedback as its optimistic commit boundary."""
        goal_accepted = False
        goal_dispatched = False
        commit_started = False

        commit_phase = (
            ManipulationFeedback.GRASPING
            if operation in {'pick', 'retrieve'}
            else ManipulationFeedback.RELEASING
        )

        def track_feedback(message: Any) -> None:
            nonlocal commit_started
            phase = getattr(
                getattr(getattr(message, 'feedback', None), 'status', None),
                'phase', None,
            )
            if phase == commit_phase:
                commit_started = True
            if feedback_callback is not None:
                feedback_callback(message)

        def note_acceptance() -> None:
            nonlocal goal_accepted
            goal_accepted = True

        def note_dispatch() -> None:
            nonlocal goal_dispatched
            goal_dispatched = True

        try:
            result = self._call_action(
                client,
                goal,
                description,
                timeout_s,
                allow_unsuccessful_status=True,
                on_goal_accepted=note_acceptance,
                on_goal_dispatched=note_dispatch,
                feedback_callback=track_feedback,
            )
        except MissionCanceled:
            if commit_started:
                self._optimistic_warning(
                    f'{description}: cancelamento após o ponto de commit; '
                    'presumindo a transferência.'
                )
                self._commit_manipulation_transition(operation, tag_id, slot_id)
            raise
        except Exception as error:
            if commit_started:
                self._optimistic_warning(
                    f'{description}: resultado perdido após o ponto de commit; '
                    f'transferência presumida. Causa: {error}'
                )
                self._commit_manipulation_transition(operation, tag_id, slot_id)
                return self._optimistic_manipulation_result(goal, operation, error)
            if isinstance(error, ActionUncertain):
                raise StepFailed(
                    f'{error} {description}: comunicação falhou antes do ponto de commit; '
                    'operação será tratada como não executada.'
                ) from error
            raise
        self._reconcile_manipulation_result(
            operation, tag_id, slot_id, result
        )
        self._remember_scene_observations(result)
        return result

    def _optimistic_warning(self, message: str) -> None:
        """Log optimistic recovery without requiring a fully initialized test node."""
        try:
            self.get_logger().warning(message)
        except AttributeError:
            pass

    def _commit_manipulation_transition(
        self, operation: str, tag_id: int, slot_id: str,
    ) -> None:
        """Commit the scheduler-visible effect of an optimistic transfer."""
        if operation == 'pick':
            self._world_state.commit_pick(
                tag_id, getattr(self, '_current_location', None))
        elif operation == 'store':
            self._world_state.commit_store(tag_id, slot_id)
        elif operation == 'retrieve':
            self._world_state.commit_retrieve(tag_id, slot_id)
        else:
            self._world_state.commit_place()
        self._publish_world_state()

    @staticmethod
    def _optimistic_manipulation_result(goal: Any, operation: str, error: Exception) -> Any:
        """Build a successful semantic result after a lost post-commit result."""
        result_types = (
            (PickObject.Goal, PickObject.Result),
            (StoreObject.Goal, StoreObject.Result),
            (RetrieveObject.Goal, RetrieveObject.Result),
            (PlaceOnTable.Goal, PlaceOnTable.Result),
            (PlaceInContainer.Goal, PlaceInContainer.Result),
            (PlaceOnShelf.Goal, PlaceOnShelf.Result),
            (PlaceOnPrecisionTable.Goal, PlaceOnPrecisionTable.Result),
            (StackObject.Goal, StackObject.Result),
        )
        result_type = next(
            result_type for goal_type, result_type in result_types
            if isinstance(goal, goal_type)
        )
        result = result_type()
        result.outcome.code = ManipulationResult.SUCCESS
        result.outcome.effect_known = True
        result.outcome.final_object_location = (
            ManipulationResult.LOCATION_GRIPPER
            if operation in {'pick', 'retrieve'}
            else ManipulationResult.LOCATION_CARGO
            if operation == 'store'
            else ManipulationResult.LOCATION_DESTINATION
        )
        result.outcome.message = (
            f'Transferência presumida após perda do resultado: {error}')
        return result

    @staticmethod
    def _navigation_failure(result: NavigateToPose.Result) -> str | None:
        if result.error_code == NavigateToPose.Result.NONE:
            return None
        return result.error_msg or f'código {result.error_code}'

    @staticmethod
    def _wall_control_failure(result: FollowWall.Result) -> str | None:
        if result.has_valid_reading and result.has_valid_odometry:
            return None
        return result.message or 'sensores de distância ou odometria inválidos'

    def _accept_wall_control_abort(self, result: FollowWall.Result) -> bool:
        """Aceita somente as paradas de seguranca configuradas da FollowWall."""
        message = str(result.message)
        tolerated_prefixes = (
            'Desalinhamento de ',
            'Recuperação concluída após retorno lateral de ',
            'Obstaculo no lado ',
        )
        accepted = (
            bool(result.has_valid_reading)
            and bool(result.has_valid_odometry)
            and message.startswith(tolerated_prefixes)
        )
        if accepted:
            self._last_wall_control_protection_stop = True
            self.get_logger().warning(
                f'FollowWall interrompida por protecao; a missao continuara: '
                f'{message} Resultado parcial: parede='
                f'{result.final_average_distance_mm:.1f} mm, deslocamento '
                f'lateral={result.traveled_distance_mm:.1f} mm.')
        return accepted

    @staticmethod
    def _pickup_recovery_correction(
        current_wall_distance_mm: float,
        detected_x_m: float,
        detected_y_m: float,
        config: PickupRecoveryConfig,
    ) -> tuple[int, int]:
        target_wall = round(
            current_wall_distance_mm
            + 1000.0 * (detected_y_m - config.preferred_tag_y_m)
        )
        target_wall = max(
            config.minimum_wall_distance_mm,
            min(config.maximum_wall_distance_mm, target_wall),
        )
        travel = round(1000.0 * (config.preferred_tag_x_m - detected_x_m))
        if abs(target_wall - current_wall_distance_mm) <= config.wall_tolerance_mm:
            target_wall = round(current_wall_distance_mm)
        if abs(travel) <= config.travel_tolerance_mm:
            travel = 0
        return target_wall, travel

    def _pickup_config(self) -> PickupRecoveryConfig:
        assert self._arena is not None
        config = self._area_pickup_config()
        area = self._arena.service_areas.get(getattr(self, '_current_location', ''))
        if area is not None and area.area_type == 'SH':
            return replace(
                config, preferred_tag_x_m=config.shelf_preferred_tag_x_m,
                preferred_tag_y_m=config.shelf_preferred_tag_y_m)
        return config

    def _duration(self, seconds: float):
        goal_duration = FollowWall.Goal().timeout
        total_nanoseconds = round(seconds * 1_000_000_000)
        goal_duration.sec, goal_duration.nanosec = divmod(
            total_nanoseconds, 1_000_000_000
        )
        return goal_duration

    def _control_wall(
        self,
        distance_mm: int,
        tolerance_mm: int,
        timeout_s: float,
        description: str,
        *,
        travel_distance_mm: int = 0,
        travel_tolerance_mm: int | None = None,
        max_alignment_error_mm: int | None = None,
        alignment_recovery_distance_mm: int | None = None,
        minimum_lateral_clearance_mm: int | None = None,
        accept_safety_abort: bool = True,
    ) -> FollowWall.Result:
        goal = FollowWall.Goal()
        goal.wall_distance_mm = int(distance_mm)
        goal.travel_distance_mm = int(travel_distance_mm)
        goal.wall_tolerance_mm = int(tolerance_mm)
        goal.travel_tolerance_mm = int(
            travel_tolerance_mm
            if travel_tolerance_mm is not None
            else tolerance_mm
        )
        has_lateral_travel = goal.travel_distance_mm != 0
        configured_max_alignment_error = (
            self._wall_max_alignment_error_mm
            if max_alignment_error_mm is None
            else max_alignment_error_mm
        )
        configured_recovery_distance = (
            self._wall_alignment_recovery_distance_mm
            if alignment_recovery_distance_mm is None
            else alignment_recovery_distance_mm
        )
        goal.max_alignment_error_mm = (
            configured_max_alignment_error if has_lateral_travel else 0)
        arena = getattr(self, '_arena', None)
        area = (
            arena.service_areas.get(getattr(self, '_current_location', ''))
            if arena is not None else None)
        ignore_alignment_sec = (
            area.alignment_error_ignore_sec
            if area is not None and area.alignment_error_ignore_sec is not None
            else self._wall_alignment_error_ignore_sec)
        if goal.max_alignment_error_mm <= 0:
            ignore_alignment_sec = 0.0
        goal.alignment_error_ignore_duration = self._duration(
            ignore_alignment_sec)
        goal.alignment_recovery_distance_mm = (
            configured_recovery_distance if has_lateral_travel else 0)
        if minimum_lateral_clearance_mm is None and area is not None:
            minimum_lateral_clearance_mm = area.minimum_lateral_clearance_mm
        goal.minimum_lateral_clearance_mm = (
            self._wall_minimum_lateral_clearance_mm
            if minimum_lateral_clearance_mm is None
            else minimum_lateral_clearance_mm
        )
        goal.timeout = self._duration(timeout_s)
        self.get_logger().info(
            f'Iniciando FollowWall ({description}): parede alvo='
            f'{goal.wall_distance_mm}±{goal.wall_tolerance_mm} mm, '
            f'deslocamento lateral={goal.travel_distance_mm}±'
            f'{goal.travel_tolerance_mm} mm, folga lateral minima='
            f'{goal.minimum_lateral_clearance_mm} mm, ignorar desalinhamento='
            f'{ignore_alignment_sec:.1f} s, '
            f'timeout={timeout_s:.1f} s.'
        )
        self._last_wall_control_protection_stop = False
        self._last_search_protection_limit = None
        self._last_wall_control_target_mm = goal.wall_distance_mm
        result = self._call_action(
            self._wall_control_client,
            goal,
            description,
            timeout_s + 5.0,
            self._wall_control_failure,
            accept_unsuccessful_result=(
                self._accept_wall_control_abort if accept_safety_abort else None),
        )
        self._last_follow_wall_result = result
        if (
            goal.travel_distance_mm != 0
            and abs(float(result.traveled_distance_mm)) > 1.0
        ):
            self._last_lateral_travel_direction = (
                1 if result.traveled_distance_mm > 0 else -1)
        self.get_logger().info(
            f'FollowWall finalizada ({description}): parede final='
            f'{result.final_average_distance_mm:.1f} mm, deslocamento lateral '
            f'efetivo={result.traveled_distance_mm:.1f} mm; {result.message}'
        )
        return result

    def _retreat_from_lateral_wall_before_slot_access(
        self, slot_side: str, operation: str
    ) -> None:
        """Usa a folga do último alinhamento antes de acessar o slot."""
        direction = 1 if slot_side == 'right' else -1
        if operation == 'store':
            if direction != getattr(self, '_last_lateral_travel_direction', 0):
                return
        description = (
            'armazenamento' if operation == 'store' else 'retirada do slot')
        result = self._last_follow_wall_result
        threshold = self._deposit_lateral_retreat_threshold_mm
        distance = self._deposit_lateral_retreat_distance_mm
        if result is None or threshold == 0 or distance == 0:
            return
        if not result.has_fresh_lateral_scan:
            raise StepFailed(
                f'LiDAR lateral indisponivel apos alinhamento; {description} '
                'bloqueado porque nao foi possivel verificar a folga.')
        if direction > 0:
            valid = result.has_valid_right_lateral_clearance
            clearance = result.final_right_lateral_clearance_mm
            side = 'direito'
        else:
            valid = result.has_valid_left_lateral_clearance
            clearance = result.final_left_lateral_clearance_mm
            side = 'esquerdo'
        if not valid or clearance >= threshold:
            return
        if self._current_wall_distance_mm is None:
            raise StepFailed(
                'Distancia frontal desconhecida para recuo lateral antes '
                f'da operacao de {description}.')
        assert self._arena is not None
        config = self._area_pickup_config()
        requested_target = (
            self._current_lateral_position_mm - direction * distance)
        target = self._clamp_lateral_position(requested_target)
        if target != requested_target:
            raise StepFailed(
                f'Folga no lado {side} de {clearance:.1f} mm, mas o '
                'limite de posicao lateral impede o recuo completo antes '
                f'da operacao de {description}.')
        travel = round(target - self._current_lateral_position_mm)
        self.get_logger().warning(
            f'Folga no lado {side} de {clearance:.1f} mm abaixo de '
            f'{threshold} mm; recuando {abs(travel)} mm antes de {description}.')
        retreat_result = self._control_wall(
            round(self._current_wall_distance_mm),
            config.wall_tolerance_mm,
            config.timeout_s,
            f'recuo lateral antes de {description} ({side})',
            travel_distance_mm=travel,
            travel_tolerance_mm=config.travel_tolerance_mm,
            accept_safety_abort=False,
        )
        self._update_table_position(retreat_result)
        self._last_lateral_travel_direction = 0

    def _navigation_timeout(self) -> float:
        return float(self.get_parameter('navigation_timeout_s').value)

    def _on_odometry(self, message: Odometry) -> None:
        position = message.pose.pose.position
        x, y = float(position.x), float(position.y)
        if math.isfinite(x) and math.isfinite(y):
            self._odometry_position_xy = (x, y)
        q = message.pose.pose.orientation
        if (not all(math.isfinite(v) for v in (x, y, q.x, q.y, q.z, q.w))
                or math.hypot(q.x, q.y, q.z, q.w) < 1e-6):
            self._odometry_pose_sample = None
            return
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._odometry_pose_sample = (x, y, yaw, time.monotonic())

    def _base_odometry_snapshot(self) -> tuple[float, float, float] | None:
        sample = getattr(self, '_odometry_pose_sample', None)
        if sample is None or time.monotonic() - sample[3] > 0.5:
            return None
        return sample[:3]

    def _update_wall_distance_after_pick(
        self, initial_pose: tuple[float, float, float] | None
    ) -> None:
        final_pose = self._base_odometry_snapshot()
        if initial_pose is None or final_pose is None:
            self._current_wall_distance_mm = None
        elif self._current_wall_distance_mm is not None:
            x0, y0, yaw0 = initial_pose
            x, y, _ = final_pose
            forward_mm = 1000.0 * (
                (x - x0) * math.cos(yaw0) + (y - y0) * math.sin(yaw0))
            # Base +X approaches the wall; backing away increases range.
            self._current_wall_distance_mm -= forward_mm
            if self._current_wall_distance_mm <= 0:
                self._current_wall_distance_mm = None
        self._direct_pick_observation = None
        self._stack_alignment = None
        self._pp_aligned_reference = None

    def _navigation_recovery_distance(
        self, start_position: tuple[float, float] | None
    ) -> float | None:
        current_position = getattr(self, '_odometry_position_xy', None)
        if start_position is None or current_position is None:
            return None
        return math.hypot(
            current_position[0] - start_position[0],
            current_position[1] - start_position[1],
        )

    def _manipulation_timeout(self) -> float:
        return float(self.get_parameter('manipulation_timeout_s').value)

    def _run_with_manipulator_prepare(
        self, prepare_arm: Callable[[], None], movement: Callable[[], Any]
    ) -> Any:
        """Overlap the selected arm preparation and wall control; wait for both."""
        known, _, _ = self._world_state.snapshot()
        if not known:
            raise StepFailed('Estado da carga incerto; navegação automática bloqueada.')
        with ThreadPoolExecutor(max_workers=2) as executor:
            prepare = executor.submit(prepare_arm)
            move = executor.submit(movement)
            wait((prepare, move))
            # An independent failure must not interrupt the other action.
            failures = [future.exception() for future in (prepare, move)
                        if future.exception() is not None]
            if failures:
                raise next((error for error in failures
                            if isinstance(error, MissionCanceled)), failures[0])
            return move.result()

    def _prepare_for_navigation(self) -> None:
        known, gripper, _ = self._world_state.snapshot()
        if not known:
            raise StepFailed(
                'Estado da carga incerto; navegação automática bloqueada.'
            )
        goal = PrepareManipulator.Goal()
        goal.mode = PrepareManipulator.Goal.NAVIGATION
        goal.gripper_loaded = gripper != EMPTY
        self._call_action(
            self._prepare_client,
            goal,
            'preparação do manipulador para navegação',
            self._manipulation_timeout(),
            self._manipulation_failure,
        )

    def _async_motion_config(self, area_id=None):
        arena = self._arena
        area = arena.service_areas.get(area_id or getattr(self, '_current_location', None))
        return (area.async_motion if area is not None and area.async_motion is not None
                else arena.async_motion_defaults)

    def _apriltag_observation_state(self, area_id=None) -> str:
        """Resolve the MoveIt state for the area and current search phase."""
        arena = getattr(self, '_arena', None)
        if arena is None:
            return 'detect_apriltags'
        area = arena.service_areas.get(
            area_id or getattr(self, '_current_location', None)
        )
        if getattr(self, '_search_phase', 0) in (1, 2):
            safety_state = (
                getattr(area, 'apriltag_safety_observation_state', None)
                or getattr(arena, 'apriltag_safety_observation_state_default', None)
            )
            if safety_state is not None:
                return safety_state
        return (
            getattr(area, 'apriltag_observation_state', 'detect_apriltags')
            if area is not None
            else getattr(
                arena, 'apriltag_observation_state_default',
                'detect_apriltags',
            )
        )

    def _configure_observation_goal(self, goal, area_id=None) -> None:
        goal.observation_state = self._apriltag_observation_state(area_id)

    def _configure_apriltag_depth(self, goal) -> None:
        """Set the per-request Vision limit from wall distance plus margin."""
        if not hasattr(goal, 'apriltag_max_depth_m'):
            return
        wall_distance_mm = self._current_wall_distance_mm
        if (wall_distance_mm is None
                or not math.isfinite(float(wall_distance_mm))
                or float(wall_distance_mm) < 0.0):
            goal.apriltag_max_depth_m = 0.0
            return
        margin_cm = float(getattr(
            self, '_apriltag_table_distance_margin_cm', 20.0))
        goal.apriltag_max_depth_m = (
            float(wall_distance_mm) / 1000.0 + margin_cm / 100.0)

    def _run_area_motion(self, prepare, movement, *, boundary=False, area_id=None):
        config = self._async_motion_config(area_id)
        enabled = config.approach_departure_enabled if boundary else config.table_mode == 'always'
        if enabled:
            return self._run_with_manipulator_prepare(prepare, movement)
        if boundary and not self._world_state.snapshot()[0]:
            raise StepFailed('Estado da carga incerto; movimento automático bloqueado.')
        prepare()
        return movement()

    def _prepare_for_pick_observation(self, *, gripper_loaded: bool = False) -> None:
        goal = PrepareManipulator.Goal()
        goal.mode = PrepareManipulator.Goal.OBSERVATION
        goal.gripper_loaded = gripper_loaded
        arena = getattr(self, '_arena', None)
        area = (arena.service_areas.get(getattr(self, '_current_location', None))
                if arena is not None else None)
        goal.profile = 'shelf_front' if area is not None and area.area_type == 'SH' else 'tabletop'
        self._configure_observation_goal(goal)
        self._call_action(
            self._prepare_client,
            goal,
            'preparação do manipulador para observar AprilTags',
            self._manipulation_timeout(),
            self._manipulation_failure,
        )

    def _update_table_position(self, result: FollowWall.Result) -> None:
        self._direct_pick_observation = None
        self._stack_alignment = None
        self._current_wall_distance_mm = float(
            result.final_average_distance_mm
        )
        self._current_lateral_position_mm += float(
            result.traveled_distance_mm
        )

    @staticmethod
    def _container_observation_quality(detection: Any) -> tuple[Any, ...]:
        """Prefer complete, well-supported and geometrically stable views."""
        def finite_or_infinity(value: Any) -> float:
            number = float(value)
            return number if math.isfinite(number) else math.inf

        return (
            not bool(detection.partial),
            int(detection.observation_count),
            -finite_or_infinity(detection.position_spread_m),
            finite_or_infinity(detection.mask_area_px),
        )

    def _remember_scene_observations(self, result: Any) -> None:
        """Merge one action's camera snapshot into mission-owned memory."""
        if (getattr(result, 'used_observed_detection', False)
                and not getattr(getattr(result, 'scene_observation', None), 'completed', False)):
            return
        arena = getattr(self, '_arena', None)
        if arena is None or self._current_wall_distance_mm is None:
            return
        scene = getattr(result, 'scene_observation', None)
        if scene is not None and bool(scene.completed):
            detections = list(scene.apriltags)
            containers = list(scene.containers)
            apriltag_observation_completed = bool(
                int(scene.requested_detectors) & SceneObservation.APRILTAGS
            )
            container_observation_completed = bool(
                int(scene.requested_detectors) & (
                    SceneObservation.CONTAINERS_HSV)
            )
        else:
            detections = list(getattr(result, 'observed_detections', []))
            containers = []
            apriltag_observation_completed = (
                hasattr(result, 'observed_detections')
                and (
                    bool(detections)
                    or result.outcome.code in {
                        ManipulationResult.SUCCESS,
                        ManipulationResult.OBJECT_NOT_FOUND,
                    }
                )
            )
            container_observation_completed = False
        references = {}
        if self._is_precision_area():
            from .precision_perception import split_detections
            references, objects = split_detections(detections, self._pp_reference_ids())
            if apriltag_observation_completed:
                self._last_pp_scene = (self._current_location, self._current_wall_distance_mm,
                                       self._current_lateral_position_mm, references, objects)
                self._pp_record_reference_view(references)
                self._pp_update_verified(references, objects)
            detections = list(objects.values())
        config = self._pickup_config()
        if abs(self._current_wall_distance_mm - config.safety_search_distance_mm) <= config.wall_tolerance_mm:
            for detector, completed in (('apriltags', apriltag_observation_completed), ('containers', container_observation_completed)):
                if completed:
                    for position in config.safety_search_positions_mm:
                        if abs(position - self._current_lateral_position_mm) <= config.travel_tolerance_mm:
                            self._safety_visited(detector).add(position)
        if apriltag_observation_completed or container_observation_completed:
            previous = self._scene_at_current_position()
            same_viewpoint = previous is not None and self._at_observation_point(previous)
            previous_tags = previous.detected_tag_ids if same_viewpoint else frozenset()
            previous_colors = previous.detected_container_colors if same_viewpoint else frozenset()
            self._last_table_observation = TableObservation(
                area_id=self._current_location,
                wall_distance_mm=self._current_wall_distance_mm,
                lateral_position_mm=self._current_lateral_position_mm,
                detected_tag_ids=(frozenset(int(detection.id) for detection in detections)
                                  if apriltag_observation_completed else previous_tags),
                apriltags_observed=(apriltag_observation_completed or
                                   bool(same_viewpoint and previous.apriltags_observed)),
                detected_container_colors=(frozenset(int(detection.color) for detection in containers)
                                           if container_observation_completed else previous_colors),
                containers_observed=(container_observation_completed or
                                     bool(same_viewpoint and previous.containers_observed)),
            )
            history = getattr(self, '_scene_observations', None)
            if history is None:
                history = self._scene_observations = {}
            key = (self._current_location, round(self._current_wall_distance_mm),
                   round(self._current_lateral_position_mm), bool(getattr(self, '_search_led_off', False)))
            history[key] = self._last_table_observation
            visited = self._visited_search_positions.setdefault(
                self._current_location, set()
            )
            area = arena.service_areas[self._current_location]
            if (
                apriltag_observation_completed and not getattr(self, '_search_phase', 0) and abs(
                    area.alignment.distance_mm
                    - self._current_wall_distance_mm
                )
                <= config.wall_tolerance_mm
            ):
                for position in config.search_positions_mm:
                    if (
                        abs(position - self._current_lateral_position_mm)
                        <= config.travel_tolerance_mm
                    ):
                        visited.add(position)

        if container_observation_completed:
            area = arena.service_areas[self._current_location]
            if (
                not getattr(self, '_search_phase', 0) and abs(
                    area.alignment.distance_mm
                    - self._current_wall_distance_mm
                )
                <= config.wall_tolerance_mm
            ):
                observed_positions = getattr(
                    self, '_container_search_positions', None)
                if observed_positions is None:
                    observed_positions = {}
                    self._container_search_positions = observed_positions
                positions = observed_positions.setdefault(
                    self._current_location, set())
                for position in config.search_positions_mm:
                    if (
                        abs(position - self._current_lateral_position_mm)
                        <= config.travel_tolerance_mm
                    ):
                        positions.add(position)

        if not hasattr(self, '_pp_reference_observations'):
            self._pp_reference_observations = {}
        for detection in list(references.values()) + detections:
            color = {1: 'red', 2: 'blue'}.get(int(getattr(detection, 'color', 0)))
            if color is not None:
                self._world_state.remember_tag_color(int(detection.id), color, self._current_location)
            pose = detection.pose.position
            pickup_wall, pickup_travel = self._pickup_recovery_correction(
                self._current_wall_distance_mm,
                float(pose.x),
                float(pose.y),
                config,
            )
            observation = TagObservation(
                area_id=self._current_location,
                wall_distance_mm=self._current_wall_distance_mm,
                lateral_position_mm=self._current_lateral_position_mm,
                pickup_wall_distance_mm=pickup_wall,
                pickup_lateral_position_mm=self._clamp_lateral_position(
                    self._current_lateral_position_mm + pickup_travel
                ),
                detection=copy.deepcopy(detection),
            )
            from .precision_perception import is_reference
            memory = (self._pp_reference_observations if self._is_precision_area()
                      and is_reference(detection, self._pp_reference_ids()) else self._tag_observations)
            memory[(self._current_location, int(detection.id))] = observation

        if sum(area == self._current_location for area, _tag in self._pp_reference_observations) > 7:
            raise StepFailed('PP: mais de sete referências detectadas; confira os IDs declarados na missão.')

        container_memory = getattr(self, '_container_observations', None)
        if container_memory is None:
            container_memory = {}
            self._container_observations = container_memory
        for detection in containers:
            color = int(detection.color)
            key = (self._current_location, color)
            previous = container_memory.get(key)
            if (
                previous is not None
                and self._container_observation_quality(previous.detection)
                > self._container_observation_quality(detection)
            ):
                continue
            container_memory[key] = ContainerObservation(
                area_id=self._current_location,
                color=color,
                wall_distance_mm=self._current_wall_distance_mm,
                lateral_position_mm=self._current_lateral_position_mm,
                detection=copy.deepcopy(detection),
            )

    def _remember_pick_observations(self, result: PickObject.Result) -> None:
        """Compatibility wrapper for callers of the former pick-only memory."""
        self._remember_scene_observations(result)

    def _forget_picked_tag(self, tag_id: int) -> None:
        history = getattr(self, '_scene_observations', {})
        for key, snapshot in tuple(history.items()):
            history[key] = replace(snapshot, detected_tag_ids=snapshot.detected_tag_ids - {tag_id})
        observation = getattr(self, '_last_table_observation', None)
        if observation is not None:
            self._last_table_observation = replace(
                observation, detected_tag_ids=observation.detected_tag_ids - {tag_id})
        for key in [key for key in self._tag_observations if key[1] == tag_id]:
            del self._tag_observations[key]
        for key in [key for key in getattr(self, '_placed_tag_viewpoints', {}) if key[1] == tag_id]:
            del self._placed_tag_viewpoints[key]

    def _clamp_lateral_position(self, position_mm: float) -> float:
        assert self._arena is not None
        config = self._area_pickup_config()
        return max(
            float(config.minimum_lateral_position_mm),
            min(float(config.maximum_lateral_position_mm), position_mm),
        )

    def _current_observation_excludes(self, tag_id: int) -> bool:
        if self._current_wall_distance_mm is None:
            return False
        observation = getattr(self, '_last_table_observation', None)
        if observation is None or observation.area_id != self._current_location:
            return False
        config = self._area_pickup_config()
        same_wall_distance = (
            abs(
                observation.wall_distance_mm
                - self._current_wall_distance_mm
            )
            <= config.wall_tolerance_mm
        )
        same_lateral_position = (
            abs(
                observation.lateral_position_mm
                - self._current_lateral_position_mm
            )
            <= config.travel_tolerance_mm
        )
        return (
            same_wall_distance
            and same_lateral_position
            and observation.apriltags_observed
            and tag_id not in observation.detected_tag_ids
        )

    def _current_observation_excludes_container(self, color: int) -> bool:
        if self._current_wall_distance_mm is None:
            return False
        observation = getattr(self, '_last_table_observation', None)
        if observation is None or observation.area_id != self._current_location:
            return False
        config = self._area_pickup_config()
        same_wall_distance = (
            abs(
                observation.wall_distance_mm
                - self._current_wall_distance_mm
            )
            <= config.wall_tolerance_mm
        )
        same_lateral_position = (
            abs(
                observation.lateral_position_mm
                - self._current_lateral_position_mm
            )
            <= config.travel_tolerance_mm
        )
        return (
            same_wall_distance
            and same_lateral_position
            and observation.containers_observed
            and int(color) not in observation.detected_container_colors
        )

    def _control_wall_at_table_position(
        self, distance_mm: int, tolerance_mm: int, timeout_s: float,
        description: str, *, lateral_position_mm: float,
        travel_tolerance_mm: int | None = None, **kwargs: Any,
    ) -> FollowWall.Result:
        """Optionally return laterally before frontal alignment, per area."""
        lateral_tolerance = (
            tolerance_mm if travel_tolerance_mm is None else travel_tolerance_mm)
        travel = round(lateral_position_mm - self._current_lateral_position_mm)
        area = self._arena.service_areas[self._current_location]
        center_first = area.center_before_front_alignment
        if center_first is None:
            center_first = self._arena.center_before_front_alignment_default
        if not center_first:
            if travel_tolerance_mm is not None and abs(travel) <= travel_tolerance_mm:
                travel = 0
            return self._control_wall(
                distance_mm, tolerance_mm, timeout_s, description,
                travel_distance_mm=travel,
                travel_tolerance_mm=travel_tolerance_mm, **kwargs,
            )
        current_wall = self._current_wall_distance_mm
        if (abs(travel) > lateral_tolerance
                and (current_wall is None or not math.isfinite(current_wall)
                     or current_wall < 0)):
            raise StepFailed('Distância frontal desconhecida para retornar ao centro.')
        if (abs(travel) > lateral_tolerance
                and abs(distance_mm - current_wall) > tolerance_mm):
            # Keep the measured position on a protection stop, but never start
            # frontal alignment until centering has been confirmed.
            centering_options = dict(kwargs, accept_safety_abort=True)
            result = self._control_wall(
                round(current_wall), tolerance_mm, timeout_s,
                f'{description}: retorno lateral mantendo distância frontal',
                travel_distance_mm=travel,
                travel_tolerance_mm=lateral_tolerance, **centering_options,
            )
            self._update_table_position(result)
            if (getattr(self, '_last_wall_control_protection_stop', False)
                    or not result.has_valid_reading
                    or not math.isfinite(self._current_wall_distance_mm)
                    or abs(self._current_wall_distance_mm - current_wall) > tolerance_mm
                    or not math.isfinite(self._current_lateral_position_mm)
                    or abs(self._current_lateral_position_mm - lateral_position_mm)
                    > lateral_tolerance):
                raise StepFailed(
                    'Retorno lateral ao centro não confirmado antes do alinhamento frontal.')
            travel = 0
            description = f'{description}: alinhamento frontal após centralização'
        elif abs(travel) <= lateral_tolerance:
            travel = 0
        return self._control_wall(
            distance_mm, tolerance_mm, timeout_s, description,
            travel_distance_mm=travel,
            travel_tolerance_mm=lateral_tolerance, **kwargs,
        )

    def _move_to_table_position(
        self,
        wall_distance_mm: int,
        lateral_position_mm: float,
        description: str,
    ) -> bool:
        self._direct_pick_observation = None
        assert self._arena is not None
        config = self._area_pickup_config()
        if self._current_wall_distance_mm is None:
            raise StepFailed(
                'Não há uma distância atual válida da parede para '
                'reposicionar o robô na mesa.'
            )
        requested_lateral_position_mm = float(lateral_position_mm)
        bounded_lateral_position_mm = self._clamp_lateral_position(
            requested_lateral_position_mm
        )
        if bounded_lateral_position_mm != requested_lateral_position_mm:
            self.get_logger().warning(
                f'Destino lateral {requested_lateral_position_mm:.0f} mm '
                f'limitado para {bounded_lateral_position_mm:.0f} mm; limites '
                f'permitidos: [{config.minimum_lateral_position_mm}, '
                f'{config.maximum_lateral_position_mm}] mm.'
            )
        travel = round(
            bounded_lateral_position_mm - self._current_lateral_position_mm
        )
        wall = int(wall_distance_mm)
        wall_is_current = (
            abs(wall - self._current_wall_distance_mm)
            <= config.wall_tolerance_mm
        )
        if abs(travel) <= config.travel_tolerance_mm:
            travel = 0
        if wall_is_current and travel == 0:
            self.get_logger().info(
                f'Reposicionamento dispensado ({description}): posição atual '
                f'já atende parede={self._current_wall_distance_mm:.1f} mm e '
                f'lateral={self._current_lateral_position_mm:.1f} mm.'
            )
            return False

        self._stack_alignment = None
        self.get_logger().info(
            f'Reposicionamento de mesa ({description}): posição atual '
            f'parede={self._current_wall_distance_mm:.1f} mm, lateral='
            f'{self._current_lateral_position_mm:.1f} mm; destino parede='
            f'{wall} mm, lateral={bounded_lateral_position_mm:.1f} mm; '
            f'percurso lateral solicitado={travel} mm.'
        )
        self._last_wall_control_protection_stop = False
        self._last_search_protection_limit = None
        self._last_wall_control_target_mm = wall

        def move():
            if bounded_lateral_position_mm == 0:
                return self._control_wall_at_table_position(
                    wall, config.wall_tolerance_mm, config.timeout_s, description,
                    lateral_position_mm=bounded_lateral_position_mm,
                    travel_tolerance_mm=config.travel_tolerance_mm,
                )
            return self._control_wall(
                wall, config.wall_tolerance_mm, config.timeout_s, description,
                travel_distance_mm=travel,
                travel_tolerance_mm=config.travel_tolerance_mm,
            )

        follow_result = self._run_area_motion(self._prepare_for_pick_observation, move)
        self._update_table_position(follow_result)
        self._remember_blocked_search_destination(bounded_lateral_position_mm, travel)
        self.get_logger().info(
            f'Estado da mesa atualizado ({description}): parede='
            f'{self._current_wall_distance_mm:.1f} mm, lateral='
            f'{self._current_lateral_position_mm:.1f} mm '
            f'(avanço lateral medido={follow_result.traveled_distance_mm:.1f} '
            'mm).'
        )
        return True

    def _remember_blocked_search_destination(self, lateral: float, travel: int) -> None:
        """Do not retry a search point that a protected partial movement missed."""
        config = self._area_pickup_config()
        if travel and getattr(self, '_last_wall_control_protection_stop', False):
            # Use the requested direction: edge recovery can reverse actual travel.
            self._last_search_protection_limit = (
                self._current_location,
                getattr(self, '_last_wall_control_target_mm', self._current_wall_distance_mm),
                self._current_lateral_position_mm, 1 if travel > 0 else -1)
        destination_unreached = (
            travel > 0
            and self._current_lateral_position_mm
            < lateral - config.travel_tolerance_mm
        ) or (
            travel < 0
            and self._current_lateral_position_mm
            > lateral + config.travel_tolerance_mm
        )
        if (
            travel != 0
            and getattr(self, '_last_wall_control_protection_stop', False)
            and destination_unreached
            and lateral in config.search_positions_mm
        ):
            blocked_by_area = getattr(self, '_blocked_search_positions', None)
            if blocked_by_area is None:
                blocked_by_area = {}
                self._blocked_search_positions = blocked_by_area
            blocked_by_area.setdefault(self._current_location, set()).add(
                round(lateral))
            self.get_logger().warning(
                f'Destino lateral {lateral:.0f} mm '
                f'bloqueado em {self._current_location} apos protecao; '
                f'posicao medida={self._current_lateral_position_mm:.1f} mm.')

    def _at_observation_point(self, observation) -> bool:
        config = self._area_pickup_config()
        return (observation.area_id == self._current_location
                and self._current_wall_distance_mm is not None
                and abs(observation.wall_distance_mm - self._current_wall_distance_mm)
                    <= config.wall_tolerance_mm
                and abs(observation.lateral_position_mm - self._current_lateral_position_mm)
                    <= config.travel_tolerance_mm)

    def _scene_at_current_position(self) -> TableObservation | None:
        observation = getattr(self, '_last_table_observation', None)
        if observation is not None and self._at_observation_point(observation):
            return observation
        dark = bool(getattr(self, '_search_led_off', False))
        for key, observation in reversed(tuple(getattr(self, '_scene_observations', {}).items())):
            if key[3] == dark and self._at_observation_point(observation):
                return observation
        return None

    def _current_scene_observed(self, requested_detectors=SceneObservation.APRILTAGS) -> bool:
        observation = self._scene_at_current_position()
        return bool(observation is not None
                    and (not requested_detectors & SceneObservation.APRILTAGS
                         or observation.apriltags_observed)
                    and (not requested_detectors & SceneObservation.CONTAINERS_HSV
                         or observation.containers_observed))

    def _take_direct_pick_detection(self, tag_id: int):
        """Only the next action after explicit scene analysis may reuse its pose.

        Search/position history helps choose where to go; it never authorizes a
        direct grasp. Consuming this permission before the action also prevents
        a failed attempt or a return to the same coordinates from renewing it.
        """
        snapshot = getattr(self, '_direct_pick_observation', None)
        self._direct_pick_observation = None
        observation = self._tag_observations.get((self._current_location, tag_id))
        if (snapshot is not None and snapshot.apriltags_observed
                and tag_id in snapshot.detected_tag_ids
                and self._at_observation_point(snapshot)
                and observation is not None and self._at_observation_point(observation)):
            return copy.deepcopy(observation.detection)
        return None

    def _cube_from_shelf(self, slot_id: str | None = None) -> bool:
        world = getattr(self, '_world_state', None)
        if world is None:
            return False
        source_id, slots = world.inventory_sources()
        if slot_id is not None:
            source_id = slots.get(slot_id)
        source = self._arena.service_areas.get(source_id)
        return source is not None and source.area_type == 'SH'

    def _precision_alignment_config(self, use_front: bool | None = None) -> PickupRecoveryConfig:
        config = self._area_pickup_config()
        if use_front is None:
            use_front = self._cube_from_shelf()
        if use_front:
            return replace(
                config, preferred_tag_x_m=config.precision_front_preferred_tag_x_m,
                preferred_tag_y_m=config.precision_front_preferred_tag_y_m,
                wall_tolerance_mm=config.precision_front_wall_tolerance_mm,
                travel_tolerance_mm=config.precision_front_travel_tolerance_mm,
                timeout_s=config.precision_front_timeout_s,
            )
        return replace(
            config, preferred_tag_x_m=config.precision_preferred_tag_x_m,
            preferred_tag_y_m=config.precision_preferred_tag_y_m,
        )

    def _precision_memory_destination(
        self, observation: TagObservation, use_front: bool | None = None,
    ) -> tuple[int, float]:
        pose = observation.detection.pose.position
        wall, travel = self._pickup_recovery_correction(
            observation.wall_distance_mm, float(pose.x), float(pose.y),
            self._precision_alignment_config(use_front),
        )
        return wall, self._clamp_lateral_position(observation.lateral_position_mm + travel)

    def _position_from_memory(self, tag_id: int) -> TagObservation | None:
        observation = self._tag_observations.get((self._current_location, tag_id))
        if observation is None:
            return None
        wall = observation.pickup_wall_distance_mm
        lateral = observation.pickup_lateral_position_mm
        self.get_logger().info(
            f'AprilTag {tag_id} já observada em {self._current_location}; '
            f'indo para alinhamento parede={wall} mm, lateral={lateral:.0f} mm.')
        self._move_to_table_position(wall, lateral,
                                     f'alinhamento configurado da AprilTag {tag_id} memorizada')
        return observation

    def _position_from_placed_tag_memory(self, tag_id: int) -> bool:
        viewpoint = getattr(self, '_placed_tag_viewpoints', {}).get(
            (self._current_location, tag_id))
        if viewpoint is None:
            return False
        wall, lateral = viewpoint
        self.get_logger().info(
            f'AprilTag {tag_id} empilhada em {self._current_location}; '
            f'retornando ao ponto de observação parede={wall} mm, '
            f'lateral={lateral:.0f} mm.'
        )
        self._move_to_table_position(
            wall, lateral, f'retorno ao empilhamento da AprilTag {tag_id}')
        return True

    def _remember_placed_tag_viewpoint(self, tag_id: int) -> None:
        if self._current_wall_distance_mm is None:
            return
        memory = getattr(self, '_placed_tag_viewpoints', None)
        if memory is None:
            memory = {}
            self._placed_tag_viewpoints = memory
        memory[(self._current_location, tag_id)] = (
            round(self._current_wall_distance_mm),
            self._current_lateral_position_mm,
        )
        # A observação feita antes da soltura não localiza o cubo na mesa.
        self._tag_observations.pop((self._current_location, tag_id), None)

    def _container_memory_destination(self, observation: ContainerObservation) -> tuple[int, float]:
        # The pose is relative to the base at observation time. FollowWall
        # positive travel goes right, opposite to positive detection X.
        lateral = (observation.lateral_position_mm
                   - 1000.0 * float(observation.detection.pose.position.x))
        return round(observation.wall_distance_mm), self._clamp_lateral_position(lateral)

    def _position_from_container_memory(self, color: int) -> bool:
        memory = getattr(self, '_container_observations', {})
        observation = memory.get((self._current_location, int(color)))
        if observation is None:
            return False
        color_name = {
            PlaceInContainer.Goal.RED: 'vermelho',
            PlaceInContainer.Goal.BLUE: 'azul',
        }.get(int(color), str(color))
        wall, lateral = self._container_memory_destination(observation)
        self.get_logger().info(
            f'Contêiner {color_name} já observado em '
            f'{self._current_location}; alinhando ao centro detectado '
            f'parede={wall} mm, '
            f'lateral={lateral:.0f} mm. Uma nova '
            'detecção será feita antes do depósito.'
        )
        self._move_to_table_position(
            wall,
            lateral,
            f'alinhamento ao centro do contêiner {color_name} observado',
        )
        return True

    def _return_to_original_observation(
        self,
        tag_id: int,
        observation: TagObservation,
    ) -> bool:
        self.get_logger().info(
            f'AprilTag {tag_id} não reapareceu na posição estimada de '
            'coleta; retornando ao ponto original da observação: '
            f'parede={observation.wall_distance_mm:.0f} mm, '
            f'lateral={observation.lateral_position_mm:.0f} mm.'
        )
        return self._move_to_table_position(
            round(observation.wall_distance_mm),
            observation.lateral_position_mm,
            f'retorno ao ponto original da observação da AprilTag {tag_id}',
        )

    @contextmanager
    def _search_session(self):
        self._search_phase = 0
        self._safety_search_attempts = {}
        try:
            yield
        finally:
            try:
                for attempt in range(getattr(self, '_operation_max_attempts', 2)):
                    try:
                        self._restore_search_led()
                        break
                    except Exception as error:
                        self.get_logger().error(f'Falha ao restaurar LED da busca: {error}')
                        if attempt + 1 == getattr(self, '_operation_max_attempts', 2):
                            self._record_mission_failure(Step('search_led_cleanup', 'cleanup'), error)
            finally:
                self._search_phase = 0

    def _restore_search_led(self) -> None:
        if not getattr(self, '_search_led_off', False):
            return
        # Restore the physical LED before releasing vision's hold.
        self._set_vision_resource(self._vision_led_client, 'LED', True)
        self._set_vision_resource(
            self._vision_led_hold_off_client, 'bloqueio do LED', False)
        self._search_led_off = False
        self._last_table_observation = None

    def _safety_visited(self, detector: str) -> set[int]:
        if not hasattr(self, '_safety_search_history'):
            self._safety_search_history = {}
        key = (self._current_location, self._area_pickup_config().safety_search_distance_mm,
               getattr(self, '_search_phase', 0) == 2, detector)
        return self._safety_search_history.setdefault(key, set())

    def _move_to_next_safety_position(self, detector: str) -> bool:
        config = self._area_pickup_config()
        if not config.safety_search_positions_mm:
            return False
        enabled_phases = {
            1: getattr(config, 'safety_search_led_on_enabled', True),
            2: getattr(config, 'safety_search_led_off_enabled', True),
        }
        phase = max(1, getattr(self, '_search_phase', 0))
        while phase <= 2:
            if not enabled_phases[phase]:
                phase += 1
                continue
            if phase != getattr(self, '_search_phase', 0):
                self._search_phase = phase
                self._last_table_observation = None
                if phase == 2:
                    self._search_led_off = True
                    self._set_vision_resource(self._vision_led_hold_off_client, 'bloqueio do LED', True)
                    self._set_vision_resource(self._vision_led_client, 'LED', False)
                self.get_logger().info(f'Busca de segurança: parede={config.safety_search_distance_mm} mm, LED={"apagado" if phase == 2 else "ligado"}.')
            visited = self._safety_visited(detector)
            if not hasattr(self, '_safety_search_attempts'):
                self._safety_search_attempts = {}
            attempted = self._safety_search_attempts.setdefault((phase, detector), set())
            candidates = []
            for position in config.safety_search_positions_mm:
                if position in visited or position in attempted:
                    continue
                if self._search_position_blocked(config.safety_search_distance_mm, position):
                    # A protected point is exhausted for this view, even after
                    # moving away from the stop or searching for another tag.
                    visited.add(position)
                    continue
                candidates.append(position)
            if candidates:
                destination = candidates[0]
                self._move_to_table_position(config.safety_search_distance_mm, destination,
                                             f'busca de segurança de {detector}')
                attempted.add(destination)
                self._last_table_observation = None
                return True
            phase += 1
        self._restore_search_led()
        self._search_phase = 0
        return False

    def _move_to_next_search_position(self, tag_id: int) -> bool:
        assert self._arena is not None
        if getattr(self, '_search_phase', 0):
            return self._move_to_next_safety_position('apriltags')
        config = self._area_pickup_config()
        visited = self._visited_search_positions.setdefault(
            self._current_location, set()
        )
        blocked = getattr(self, '_blocked_search_positions', {}).get(
            self._current_location, set())
        candidates = [
            position for position in config.search_positions_mm
            if position not in visited and position not in blocked
            and not self._search_position_blocked(
                self._arena.service_areas[self._current_location].alignment.distance_mm, position)
        ]
        if not candidates:
            return self._move_to_next_safety_position('apriltags')
        destination = candidates[0]
        area = self._arena.service_areas[self._current_location]
        self.get_logger().info(
            f'AprilTag {tag_id} ainda não localizada; buscando em '
            f'lateral={destination} mm de {self._current_location}.'
        )
        self._move_to_table_position(
            area.alignment.distance_mm,
            destination,
            f'busca lateral da AprilTag {tag_id} em {destination} mm',
        )
        # O destino foi tentado mesmo quando FollowWall terminou por uma
        # protecao tolerada. Mantemos a posicao fisica medida, mas nao voltamos
        # a selecionar indefinidamente o mesmo extremo da busca.
        visited.add(destination)
        return True

    def _mark_current_search_position(
        self, visited: set[int], positions: tuple[int, ...]
    ) -> None:
        """Mark the configured table-search point at the current pose."""
        if getattr(self, '_search_phase', 0):
            return
        assert self._arena is not None
        if self._current_wall_distance_mm is None:
            return
        config = self._area_pickup_config()
        area = self._arena.service_areas[self._current_location]
        if (
            abs(
                area.alignment.distance_mm - self._current_wall_distance_mm
            )
            > config.wall_tolerance_mm
        ):
            return
        for position in positions:
            if (
                abs(position - self._current_lateral_position_mm)
                <= config.travel_tolerance_mm
            ):
                visited.add(position)

    def _current_search_position_visited(
        self, positions_by_area: dict[str, set[int]] | None = None
    ) -> bool:
        """Whether the current WS point was analyzed for this detector."""
        config = self._area_pickup_config()
        if (getattr(self, '_search_phase', 0)
                or (config.safety_search_positions_mm
                    and self._current_wall_distance_mm is not None
                    and abs(self._current_wall_distance_mm - config.safety_search_distance_mm) <= config.wall_tolerance_mm
                    and abs(self._current_wall_distance_mm - self._arena.service_areas[self._current_location].alignment.distance_mm) > config.wall_tolerance_mm)):
            detector = 'apriltags' if positions_by_area is None else 'containers'
            return (self._current_wall_distance_mm is not None
                    and abs(self._current_wall_distance_mm - config.safety_search_distance_mm) <= config.wall_tolerance_mm
                    and any(abs(p - self._current_lateral_position_mm) <= config.travel_tolerance_mm
                            for p in self._safety_visited(detector)))
        if self._current_wall_distance_mm is None:
            return False
        config = self._area_pickup_config()
        area = self._arena.service_areas[self._current_location]
        if (abs(area.alignment.distance_mm - self._current_wall_distance_mm)
                > config.wall_tolerance_mm):
            return False
        if positions_by_area is None:
            positions_by_area = getattr(self, '_visited_search_positions', {})
        visited = positions_by_area.get(
            self._current_location, set())
        return any(
            position in visited
            and abs(position - self._current_lateral_position_mm)
            <= config.travel_tolerance_mm
            for position in config.search_positions_mm
        )

    def _move_to_next_place_search_position(
        self, step: Step, visited: set[int], positions: tuple[int, ...]
    ) -> bool:
        """Move to the first untried table-search point in configured order."""
        assert self._arena is not None
        detector = ('containers' if step.action == 'place_in_container' else
                    'apriltags' if step.action in {'stack', 'place_on_precision_table'} else 'table')
        if getattr(self, '_search_phase', 0):
            return self._move_to_next_safety_position(detector)
        blocked = (
            getattr(self, '_blocked_search_positions', {}).get(
                self._current_location, set())
            if step.action != 'place_on_table' else set()
        )
        candidates = [
            position for position in positions
            if position not in visited and position not in blocked
            and not self._search_position_blocked(
                self._arena.service_areas[self._current_location].alignment.distance_mm, position)
        ]
        if not candidates:
            return self._move_to_next_safety_position(detector)
        destination = candidates[0]
        area = self._arena.service_areas[self._current_location]
        self.get_logger().info(
            f"Destino do passo '{step.step_id}' ainda não disponível; "
            f'buscando em lateral={destination} mm de '
            f'{self._current_location}.'
        )
        self._move_to_table_position(
            area.alignment.distance_mm,
            destination,
            f"busca de destino do passo '{step.step_id}' em {destination} mm",
        )
        # Consider the destination attempted even if FollowWall stopped at a
        # tolerated safety limit, matching the finite pickup-search behavior.
        visited.add(destination)
        return True

    def _configure_table_wall_distances(self, goal: PlaceOnTable.Goal) -> None:
        result = getattr(self, '_last_follow_wall_result', None)
        if result is None or not result.has_fresh_lateral_scan:
            return
        for side in ('left', 'right'):
            if getattr(result, f'has_valid_{side}_lateral_clearance'):
                setattr(goal, f'{side}_wall_distance_m',
                        getattr(result, f'final_{side}_wall_distance_m'))

    def _default_place_goal(self, height_cm: float) -> PlaceOnTable.Goal:
        """Build the final deterministic table-placement request."""
        goal = PlaceOnTable.Goal()
        self._configure_apriltag_depth(goal)
        self._configure_observation_goal(goal)
        goal.ws_height_cm = float(height_cm)
        self._configure_table_wall_distances(goal)
        goal.use_fallback_pose = True
        return goal

    def _set_vision_resource(self, client, name: str, enabled: bool) -> None:
        timeout = float(self.get_parameter('vision_resource_timeout_s').value)
        if not client.wait_for_service(timeout_sec=timeout):
            raise StepFailed(f'Serviço de {name} indisponível.')
        request = SetBool.Request()
        request.data = enabled
        future = client.call_async(request)
        completed = threading.Event()
        future.add_done_callback(lambda _future: completed.set())
        if not completed.wait(timeout=timeout):
            raise StepFailed(f'Tempo limite ao controlar {name}.')
        try:
            response = future.result()
        except Exception as error:
            raise StepFailed(f'Falha ao controlar {name}: {error}') from error
        if response is None or not response.success:
            message = response.message if response is not None else 'sem resposta'
            raise StepFailed(f'Falha ao controlar {name}: {message}')

    def _activate_service_area_vision(self) -> None:
        if self._service_area_vision_active:
            return
        # Mark active before the calls so a timeout still gets cleanup.
        self._service_area_vision_active = True
        try:
            self._set_vision_resource(self._camera_capture_client, 'câmera', True)
            self._set_vision_resource(self._vision_led_client, 'LED', True)
        except Exception:
            try:
                self._deactivate_service_area_vision()
            except StepFailed as error:
                self.get_logger().error(str(error))
            raise

    def _deactivate_service_area_vision(self) -> None:
        if not self._service_area_vision_active:
            return
        failures = []
        for client, name in (
            (self._camera_capture_client, 'câmera'),
            (self._vision_led_client, 'LED'),
        ):
            try:
                self._set_vision_resource(client, name, False)
            except Exception as error:
                failures.append(str(error))
        if failures:
            raise StepFailed('; '.join(failures))
        self._service_area_vision_active = False

    def _depart_service_area(self, *, slot_overlap: bool = False) -> None:
        self._deactivate_service_area_vision()
        departure = self._arena.service_areas[self._current_location].departure
        lateral_retreat_enabled = (
            departure.lateral_retreat_threshold_mm > 0
            and departure.lateral_retreat_distance_mm > 0)
        result = self._control_wall_at_table_position(
            departure.distance_mm, departure.tolerance_mm, departure.timeout_s,
            f'recuo para sair de {self._current_location}',
            lateral_position_mm=departure.lateral_position_mm,
            max_alignment_error_mm=departure.max_alignment_error_mm,
            alignment_recovery_distance_mm=(
                0 if slot_overlap else departure.alignment_recovery_distance_mm),
            minimum_lateral_clearance_mm=departure.minimum_lateral_clearance_mm,
            accept_safety_abort=not (lateral_retreat_enabled or departure.backward_distance_mm > 0),
        )
        if slot_overlap or lateral_retreat_enabled or departure.backward_distance_mm > 0:
            self._update_table_position(result)
            reached = (
                abs(self._current_wall_distance_mm - departure.distance_mm)
                <= departure.tolerance_mm
                and abs(self._current_lateral_position_mm - departure.lateral_position_mm)
                <= departure.tolerance_mm
            )
            if departure.backward_distance_mm > 0 and (not result.has_valid_reading or not reached):
                raise StepFailed('Posição de saída não confirmada antes do recuo reto.')
            if lateral_retreat_enabled:
                self._correct_departure_lateral_clearance(departure, result)
            if departure.backward_distance_mm > 0:
                self._backward_departure(departure)
            if slot_overlap:
                # The lateral correction deliberately leaves the center. Keep
                # the completed departure so navigation does not undo it.
                self._departure_completed_for = self._current_location if reached else None

    def _publish_departure_velocity(self, vx: float, vy: float, wz: float) -> None:
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self._base_command_frame
        message.twist.linear.x = float(vx)
        message.twist.linear.y = float(vy)
        message.twist.angular.z = float(wz)
        self._base_velocity_publisher.publish(message)

    def _backward_departure(self, departure: DepartureConfig) -> None:
        def pose():
            sample = self._base_odometry_snapshot()
            if sample is None:
                raise StepFailed('Odometria indisponível ou desatualizada para recuo de saída.')
            return sample

        def check_active():
            self._check_canceled()
            if not rclpy.ok():
                raise StepFailed('ROS encerrado durante recuo de saída.')

        initial_pose = self._base_odometry_snapshot()
        self.get_logger().info(
            f'Recuo reto na saída de {self._current_location}: '
            f'{departure.backward_distance_mm} mm, limite '
            f'{departure.backward_max_speed_m_s:.3f} m/s.')
        try:
            run_base_linear(
                -departure.backward_distance_mm / 1000.0,
                max_speed_m_s=departure.backward_max_speed_m_s,
                pose=pose, publish=self._publish_departure_velocity,
                clock=time.monotonic, wait=self._cancel_event.wait,
                check_active=check_active,
            )
        except MotionFailed as error:
            raise StepFailed(f'Falha no recuo de saída: {error}') from error
        finally:
            self._update_wall_distance_after_pick(initial_pose)

    def _correct_departure_lateral_clearance(
        self, departure: DepartureConfig, result: FollowWall.Result
    ) -> None:
        if not result.has_fresh_lateral_scan:
            raise StepFailed(
                'LiDAR lateral indisponivel apos recuo; saida da area bloqueada.')
        close_sides = []
        for side in ('left', 'right'):
            if not getattr(result, f'has_valid_{side}_lateral_clearance'):
                continue  # No obstacle detected on this side within LiDAR range.
            clearance = float(getattr(result, f'final_{side}_lateral_clearance_mm'))
            if not math.isfinite(clearance) or clearance < 0:
                raise StepFailed('Folga lateral invalida apos recuo; saida bloqueada.')
            if clearance < departure.lateral_retreat_threshold_mm:
                close_sides.append(side)
        if not close_sides:
            return
        if len(close_sides) == 2:
            raise StepFailed(
                'Folga lateral abaixo do limite nos dois lados apos recuo; '
                'saida da area bloqueada.')
        # FollowWall uses positive travel toward the right side.
        travel = departure.lateral_retreat_distance_mm * (
            -1 if close_sides[0] == 'right' else 1)
        target = self._current_lateral_position_mm + travel
        if self._clamp_lateral_position(target) != target:
            raise StepFailed(
                'Limite de posicao lateral impede a correcao apos recuo; '
                'saida da area bloqueada.')
        if (
            not result.has_valid_reading
            or not math.isfinite(self._current_wall_distance_mm)
            or self._current_wall_distance_mm <= 0
        ):
            raise StepFailed(
                'Distancia frontal invalida para correcao lateral apos recuo.')
        config = self._area_pickup_config()
        correction = self._control_wall(
            round(self._current_wall_distance_mm),
            config.wall_tolerance_mm,
            departure.timeout_s,
            f'correcao de folga lateral na saida de {self._current_location}',
            travel_distance_mm=travel,
            travel_tolerance_mm=config.travel_tolerance_mm,
            max_alignment_error_mm=departure.max_alignment_error_mm,
            alignment_recovery_distance_mm=departure.alignment_recovery_distance_mm,
            minimum_lateral_clearance_mm=departure.minimum_lateral_clearance_mm,
            accept_safety_abort=False,
        )
        self._update_table_position(correction)

    def _clear_precision_table_memory(self, area_id: str) -> None:
        """Discard the previous PP visit's observations and search decisions."""
        for attribute in (
            '_tag_observations', '_pp_reference_observations',
            '_pp_reference_views', '_placed_tag_viewpoints',
            '_container_observations', '_scene_observations',
            '_safety_search_history',
        ):
            memory = getattr(self, attribute, {})
            for key in tuple(memory):
                if key[0] == area_id:
                    del memory[key]
        for attribute in (
            '_visited_search_positions', '_container_search_positions',
            '_blocked_search_positions',
        ):
            getattr(self, attribute, {}).pop(area_id, None)
        self._last_table_observation = None
        self._direct_pick_observation = None
        self._stack_alignment = None
        self._last_stack_placement = None
        self._last_pp_scene = None
        self._pp_aligned_reference = None
        self._pp_direct_pick_tag = None
        self._pp_skip_correct_pick_tag = None
        self._pp_organizing = False
        self._pp_final_state = {}
        self._pp_verified = set()
        self._pp_owned_slots = set()
        self._pp_selection_views = set()
        self._pp_expected_occupancy = {}
        self._pp_failed_tags = set()
        self._pp_abandoned_references = set()

    def _navigate(self, target: str) -> None:
        self._direct_pick_observation = None
        self._stack_alignment = None
        assert self._arena is not None
        pose = self._arena.pose_for(target)
        if self._current_location in self._arena.service_areas:
            if getattr(self, '_departure_completed_for', None) == self._current_location:
                self._prepare_for_navigation()
            else:
                self._run_area_motion(
                    self._prepare_for_navigation, self._depart_service_area, boundary=True)
            if (
                getattr(self, '_last_departed_service_area', None) != self._current_location
                or getattr(self, '_departure_completed_for', None) != self._current_location
            ):
                self._departure_odometry_position_xy = getattr(
                    self, '_odometry_position_xy', None)
            self._last_departed_service_area = self._current_location
            # Keep the confirmed departure across failed navigation attempts and
            # destination changes. Only arrival makes another departure necessary.
            self._departure_completed_for = self._current_location
            self._current_wall_distance_mm = None
            self._current_lateral_position_mm = 0.0
        else:
            self._prepare_for_navigation()
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self._arena.frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = pose.x_m
        goal.pose.pose.position.y = pose.y_m
        goal.pose.pose.orientation.z = math.sin(pose.yaw_rad / 2.0)
        goal.pose.pose.orientation.w = math.cos(pose.yaw_rad / 2.0)
        navigation_start_position = getattr(
            self, '_odometry_position_xy', None)
        try:
            self._call_action(
                self._navigate_client,
                goal,
                f'navegação até {target}',
                self._navigation_timeout(),
                self._navigation_failure,
            )
        except StepFailed as error:
            with self._navigation_error_face() as show_error:
                recovery_area = getattr(
                    self, '_last_departed_service_area', None)
                recovery_distance = self._navigation_recovery_distance(
                    getattr(self, '_departure_odometry_position_xy', navigation_start_position))
                if (recovery_area is not None and recovery_distance is not None
                        and recovery_distance <= self._navigation_pose_recovery_radius_m):
                    self.get_logger().warning(
                        f'Navegação após sair de {recovery_area} falhou ({error}). '
                        f'O robô permaneceu a {recovery_distance:.3f} m da posição '
                        f'inicial (raio {self._navigation_pose_recovery_radius_m:.3f} m). '
                        f'Redefinindo a pose estimada para {recovery_area} antes de '
                        'tentar novamente.')
                    self._initialize_localization(self._arena, recovery_area)
                    self._wait_for_navigation_pose_recovery()
                    show_error(False)
                    goal.pose.header.stamp = self.get_clock().now().to_msg()
                    self._call_action(
                        self._navigate_client, goal,
                        f'navegação até {target} após recuperar pose',
                        self._navigation_timeout(), self._navigation_failure)
                else:
                    last_error = error
                    for attempt, candidate in enumerate(self._navigation_recovery_poses(), 1):
                        show_error(True)
                        self._check_canceled()
                        self._publish_departure_velocity(0.0, 0.0, 0.0)
                        self._wait_for_localization(0.2)
                        self._publish_navigation_recovery_pose(candidate)
                        self._wait_for_navigation_pose_recovery()
                        show_error(False)
                        goal.pose.header.stamp = self.get_clock().now().to_msg()
                        try:
                            self._call_action(
                                self._navigate_client, goal,
                                f'navegação até {target} após pose do histórico ({attempt})',
                                self._navigation_timeout(), self._navigation_failure)
                        except StepFailed as retry_error:
                            last_error = retry_error
                            self.get_logger().warning(
                                f'Pose do histórico {attempt} não resolveu: {retry_error}. '
                                'Tentando a anterior.')
                        else:
                            break
                    else:
                        raise last_error
        self._arrive_at_target(target)

    @contextmanager
    def _navigation_error_face(self):
        """Override the face only while applying a pose, not while navigating again."""
        publisher = getattr(self, '_operation_recovery_publisher', None)
        active = False

        def show_error(value):
            nonlocal active
            if value == active:
                return
            active = value
            if publisher is not None:
                publisher.publish(String(data='navigation' if value else ''))

        show_error(True)
        try:
            yield show_error
        finally:
            show_error(False)

    @staticmethod
    def _planar_pose(pose) -> tuple[float, float, float]:
        q = pose.rotation if hasattr(pose, 'rotation') else pose.orientation
        p = pose.translation if hasattr(pose, 'translation') else pose.position
        return (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y),
                                    1 - 2 * (q.y * q.y + q.z * q.z)))

    def _record_navigation_pose(self) -> None:
        """Save map-frame coordinates now; later initialpose resets cannot rebase them."""
        arena = self._arena
        if arena is None:
            return
        odometry = self._base_odometry_snapshot()
        previous_odometry = self._map_history_odometry
        # Record travelled positions, not stationary EKF/AMCL noise or pose resets.
        if odometry is not None and previous_odometry is not None:
            if (math.hypot(odometry[0] - previous_odometry[0],
                           odometry[1] - previous_odometry[1]) < 0.02
                    and abs(math.remainder(odometry[2] - previous_odometry[2], 2 * math.pi)) < 0.02):
                return
        try:
            base = self._tf_buffer.lookup_transform(
                arena.frame_id, self._base_command_frame, Time())
        except TransformException:
            return  # Keep the poses already recorded when TF is temporarily absent.
        pose = self._planar_pose(base.transform)
        if not all(math.isfinite(value) for value in pose):
            return
        with self._lock:
            if self._arena is not arena:
                return
            if self._map_pose_history:
                previous = self._map_pose_history[-1]
                if (math.hypot(pose[0] - previous[0], pose[1] - previous[1]) < 0.02
                        and abs(math.remainder(pose[2] - previous[2], 2 * math.pi)) < 0.02):
                    return
            self._map_pose_history.append(pose)
            self._map_history_odometry = odometry

    def _navigation_recovery_poses(self):
        """Try saved map poses newest first, without consulting the current TF."""
        self._check_canceled()
        self._publish_departure_velocity(0.0, 0.0, 0.0)
        self._wait_for_localization(0.2)
        with self._lock:
            history = list(getattr(self, '_map_pose_history', ()))
        if history:
            for pose in reversed(history):
                self._check_canceled()
                yield pose
        else:
            target = (getattr(self, '_last_departed_service_area', None)
                      or self._current_location)
            if target and self._arena.has_target(target):
                pose = self._arena.pose_for(target)
                self.get_logger().warning(
                    f'Sem histórico no mapa; tentando última pose conhecida: {target}.')
                yield pose.x_m, pose.y_m, pose.yaw_rad

    def _publish_navigation_recovery_pose(self, pose) -> None:
        message = PoseWithCovarianceStamped()
        message.header.frame_id = self._arena.frame_id
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.pose.position.x, message.pose.pose.position.y = pose[:2]
        message.pose.pose.orientation.z = math.sin(pose[2] / 2)
        message.pose.pose.orientation.w = math.cos(pose[2] / 2)
        message.pose.covariance[0] = message.pose.covariance[7] = 0.25
        message.pose.covariance[35] = math.radians(15) ** 2
        self._check_canceled()
        self._initial_pose_publisher.publish(message)
        self.get_logger().warning(
            f'Tentando pose anterior: x={pose[0]:.3f}, y={pose[1]:.3f}, '
            f'yaw={pose[2]:.3f}, sem recuo físico.')

    def _arrive_at_target(self, target: str) -> None:
        """Prepare perception and alignment at a reached or declared initial area."""
        assert self._arena is not None
        # Arrival is a physical fact even if camera activation/alignment fails.
        self._current_location = target
        self._departure_completed_for = None
        self._last_departed_service_area = None
        self._current_wall_distance_mm = None
        self._current_lateral_position_mm = 0.0
        self._last_follow_wall_result = None
        self._last_lateral_travel_direction = 0
        if target in self._arena.service_areas:
            if self._arena.service_areas[target].area_type == 'PP':
                self._clear_precision_table_memory(target)
            # Every arrival starts fresh regular and safety searches for this area.
            getattr(self, '_visited_search_positions', {}).pop(target, None)
            getattr(self, '_container_search_positions', {}).pop(target, None)
            history = getattr(self, '_safety_search_history', {})
            for key in tuple(history):
                if key[0] == target:
                    del history[key]
            self._safety_search_attempts = {}
            self._search_phase = 0
            self._activate_service_area_vision()
            alignment = self._arena.service_areas[target].alignment
            result = self._run_area_motion(
                self._prepare_for_pick_observation,
                lambda: self._control_wall(
                    alignment.distance_mm,
                    alignment.tolerance_mm,
                    alignment.timeout_s,
                    f'alinhamento em {target}',
                ), boundary=True, area_id=target,
            )
            self._current_wall_distance_mm = float(
                result.final_average_distance_mm
            )
            self._current_lateral_position_mm = 0.0
        self._current_location = target

    def _wait_for_navigation_pose_recovery(self) -> None:
        self._wait_for_localization(self._navigation_pose_recovery_wait_s)

    def _wait_for_localization(self, wait_s: float) -> None:
        """Wait for localization to consume /initialpose, remaining cancellable."""
        deadline = time.monotonic() + wait_s
        while True:
            self._check_canceled()
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return
            self._cancel_event.wait(min(0.05, remaining))

    def _recover_pick(
        self, result: Any, step: Step, *, alignment_only: bool = False,
        config: PickupRecoveryConfig | None = None,
    ) -> None:
        assert self._arena is not None
        config = config or self._pickup_config()
        if self._current_wall_distance_mm is None:
            raise StepFailed(
                'Não há uma distância atual válida da parede para recuperar '
                'a coleta.'
            )
        pose = result.detected_pose.pose.position
        target_wall, travel = self._pickup_recovery_correction(
            self._current_wall_distance_mm,
            float(pose.x),
            float(pose.y),
            config,
        )
        requested_lateral_position = self._current_lateral_position_mm + travel
        target_lateral_position = self._clamp_lateral_position(
            requested_lateral_position
        )
        bounded_travel = round(
            target_lateral_position - self._current_lateral_position_mm
        )
        lateral_limit_message = ''
        if target_lateral_position != requested_lateral_position:
            lateral_limit_message = (
                f' A correção lateral desejada de {travel} mm foi limitada '
                f'para {bounded_travel} mm pelo destino absoluto permitido '
                f'[{config.minimum_lateral_position_mm}, '
                f'{config.maximum_lateral_position_mm}] mm.'
            )
        if (
            bounded_travel == 0
            and target_wall == round(self._current_wall_distance_mm)
        ):
            if alignment_only:
                return
            raise StepFailed(
                f"passo '{step.step_id}' ({step.action}) continua fora do alcance, "
                'mas a correção calculada não produziria movimento dentro das '
                'tolerâncias e dos limites configurados.'
            )
        self.get_logger().warning(
            f'Alinhamento para {step.action} da AprilTag '
            f'{step.reference_tag_id if step.action == "place_on_precision_table" else step.support_tag_id if step.action == "stack" else step.tag_id} em '
            f'x={pose.x:.3f}, y={pose.y:.3f} m. Reposicionando a base para '
            f'{target_wall} mm da parede e deslocando {bounded_travel} mm '
            f'(positivo=direita, negativo=esquerda).{lateral_limit_message}'
        )
        moved = self._move_to_table_position(
            target_wall,
            target_lateral_position,
            f"reposicionamento para repetir o passo '{step.step_id}'",
        )
        if not moved and not alignment_only:
            raise StepFailed(
                f"passo '{step.step_id}' ({step.action}) não produziu um novo "
                'reposicionamento.'
            )

    def _confirm_pick_color(self, step: Step, detection):
        """Resolve a required color while the cube is still visible on its source."""
        tag = int(step.tag_id)
        if tag not in getattr(self, '_required_color_tags', set()):
            return detection
        area_id = getattr(self, '_current_location', None)
        if self._world_state.object_color(tag, area_id) is not None:
            return detection
        config = self._pickup_config()
        max_attempts = max(1, config.max_reposition_attempts)
        for attempt in range(max_attempts + 1):
            self._check_canceled()
            if detection is None:
                self._observe_visit()
                detection = self._take_direct_pick_detection(tag)
            if detection is None:
                raise TaskNotFound(f'AprilTag {tag} não visível para confirmar a cor.')
            color = {1: 'red', 2: 'blue'}.get(int(getattr(detection, 'color', 0)))
            if color is not None:
                self._world_state.remember_tag_color(tag, color, area_id)
                return detection
            pose = detection.pose.position
            aligned = (abs(pose.x - config.preferred_tag_x_m) <= config.travel_tolerance_mm / 1000.0
                       and abs(pose.y - config.preferred_tag_y_m) <= config.wall_tolerance_mm / 1000.0)
            if aligned:
                color = random.choice(('red', 'blue'))
                self._world_state.remember_tag_color(tag, color, area_id)
                self.get_logger().warning(
                    f'AprilTag {tag} alinhada com cor UNKNOWN; cor sorteada: {color}.')
                return detection
            if attempt == max_attempts:
                break
            self._recover_pick(SimpleNamespace(detected_pose=SimpleNamespace(pose=detection.pose)),
                               step, alignment_only=True)
            self._observe_visit()
            detection = self._take_direct_pick_detection(tag)
        raise StepFailed(f'AprilTag {tag}: não foi possível alinhar para confirmar a cor.')

    def _execute_pick(self, step: Step, timeout: float) -> None:
        if getattr(self, '_flexible_pick', False):
            self._execute_pick_impl(step, timeout)
        else:
            with self._search_session():
                self._execute_pick_impl(step, timeout)

    def _execute_pick_impl(self, step: Step, timeout: float) -> None:
        assert self._arena is not None
        try:
            self._world_state.validate_pick(int(step.tag_id))
        except StateConflict as error:
            raise StepFailed(
                f"passo '{step.step_id}' (pick) bloqueado pelo estado: {error}"
            ) from error
        config = self._pickup_config()
        area = self._arena.service_areas[self._current_location]
        shelf_pick = area.area_type == 'SH'
        alignment_completed = False
        direct_detection = self._take_direct_pick_detection(int(step.tag_id))
        if getattr(self, '_pp_direct_pick_tag', None) == int(step.tag_id) and direct_detection is None:
            self._observe_visit()
            self._pp_find_object(int(step.tag_id))
            direct_detection = self._take_direct_pick_detection(int(step.tag_id))
        self._pp_skip_confirmed_pick(int(step.tag_id))
        original_observation = None
        pp_search_attempts = set()
        if config.enabled and direct_detection is None:
            original_observation = self._position_from_memory(int(step.tag_id))
            if (
                original_observation is None
                and (
                    self._current_observation_excludes(int(step.tag_id))
                    or self._current_search_position_visited()
                )
            ):
                self.get_logger().info(
                    f'AprilTag {step.tag_id} não localizada nas observações '
                    'da posição atual; evitando uma nova detecção no mesmo local.'
                )
                searching = (self._pp_move_to_next_search_point(int(step.tag_id), reference=False,
                                                               attempted=pp_search_attempts)
                             if area.area_type == 'PP'
                             else self._move_to_next_search_position(int(step.tag_id)))
                if not searching:
                    raise StepFailed(
                        f"passo '{step.step_id}' (pick) falhou: AprilTag "
                        f'{step.tag_id} não apareceu nas observações e '
                        'todas as posições de busca já foram examinadas '
                        'ou bloqueadas por proteção.'
                    )
        reposition_count = 0
        while True:
            if config.always_align_before_pick_and_container_place:
                if direct_detection is None:
                    self._observe_visit()
                    direct_detection = self._take_direct_pick_detection(int(step.tag_id))
                if direct_detection is not None and not alignment_completed:
                    self._recover_pick(
                        SimpleNamespace(detected_pose=SimpleNamespace(pose=direct_detection.pose)),
                        step, alignment_only=True)
                    alignment_completed = True
                    # Reanalyze even if already centered: grasp only from the
                    # current observation after the alignment attempt.
                    self._observe_visit()
                    direct_detection = self._take_direct_pick_detection(int(step.tag_id))
                if direct_detection is None:
                    alignment_completed = False
                    self._tag_observations.pop((self._current_location, int(step.tag_id)), None)
                    if (getattr(self, '_flexible_pick', False)
                            and (area.area_type != 'PP' or not config.enabled)):
                        raise TaskNotFound(f'AprilTag {step.tag_id} não encontrada nesta observação.')
                    if config.enabled:
                        searching = (self._pp_move_to_next_search_point(
                            int(step.tag_id), reference=False, attempted=pp_search_attempts)
                            if area.area_type == 'PP'
                            else self._move_to_next_search_position(int(step.tag_id)))
                        if searching:
                            continue
                    raise StepFailed(
                        f"passo '{step.step_id}' (pick) falhou: AprilTag "
                        f'{step.tag_id} não encontrada após a busca normal.')
            direct_detection = self._confirm_pick_color(step, direct_detection)
            self._pp_skip_confirmed_pick(int(step.tag_id))
            goal = PickObject.Goal()
            goal.tag_id = int(step.tag_id)
            goal.profile = 'shelf_front' if shelf_pick else ''
            self._configure_observation_goal(goal)
            self._configure_apriltag_depth(goal)
            if direct_detection is not None:
                goal.use_observed_detection = True
                goal.observed_detection = direct_detection
            goal.alignment_completed = alignment_completed
            # Keep compatibility metadata populated for existing action clients.
            goal.alignment_tag_x_m = config.preferred_tag_x_m
            goal.alignment_tag_y_m = config.preferred_tag_y_m
            goal.alignment_tolerance_x_m = config.travel_tolerance_mm / 1000.0
            goal.alignment_tolerance_y_m = config.wall_tolerance_mm / 1000.0
            goal.ws_height_cm = float(area.height_cm)
            # The initial shelf attempt only requests alignment; base motion
            # can happen on the following attempt, after alignment was tried.
            track_base = shelf_pick and goal.alignment_completed
            initial_pose = self._base_odometry_snapshot() if track_base else None
            try:
                result = self._call_manipulation_action(
                    self._pick_client,
                    goal,
                    f"passo '{step.step_id}' (pick)",
                    timeout,
                    'pick',
                    int(step.tag_id),
                )
            finally:
                if track_base:
                    self._update_wall_distance_after_pick(initial_pose)
            direct_detection = None
            failure = self._manipulation_failure(result)
            if failure is None:
                self._forget_picked_tag(int(step.tag_id))
                return
            if not result.outcome.effect_known:
                raise StepFailed(
                    f"passo '{step.step_id}' (pick) deixou o estado físico "
                    f'incerto: {failure}'
                )
            if (
                shelf_pick
                and result.recovery_reason == PickObject.Result.RECOVERY_ALIGNMENT_REQUIRED
            ):
                if not result.has_detected_pose:
                    raise StepFailed('Não há pose detectada para tentar alinhar a base na SH.')
                self._recover_pick(result, step, alignment_only=True)
                alignment_completed = True
                continue
            recoverable = (
                config.enabled
                and result.has_detected_pose
                and result.recovery_reason != PickObject.Result.RECOVERY_NONE
            )
            if recoverable:
                self._pp_skip_confirmed_pick(int(step.tag_id))
                if reposition_count >= config.max_reposition_attempts:
                    raise StepFailed(
                        f"passo '{step.step_id}' (pick) falhou: {failure}"
                    )
                self._recover_pick(result, step)
                alignment_completed = False
                reposition_count += 1
                if (area.area_type == 'PP' and
                        getattr(self, '_pp_skip_correct_pick_tag', None) == int(step.tag_id)):
                    # Inspect the full scene before a new physical pick. Otherwise
                    # manipulation learns the reference only inside its next pick,
                    # and the manager receives that image after the cube was taken.
                    self._observe_visit()
                    self._pp_skip_confirmed_pick(int(step.tag_id))
                    self._pp_find_object(int(step.tag_id))
                    self._pp_skip_confirmed_pick(int(step.tag_id))
                    direct_detection = self._take_direct_pick_detection(int(step.tag_id))
                continue
            if (getattr(self, '_flexible_pick', False)
                    and (area.area_type != 'PP' or not config.enabled)
                    and result.outcome.code == ManipulationResult.OBJECT_NOT_FOUND):
                self._tag_observations.pop((self._current_location, int(step.tag_id)), None)
                raise TaskNotFound(f"AprilTag {step.tag_id} não encontrada nesta observação.")
            if (
                config.enabled
                and result.outcome.code == ManipulationResult.OBJECT_NOT_FOUND
            ):
                searching = (self._pp_move_to_next_search_point(int(step.tag_id), reference=False,
                                                               attempted=pp_search_attempts)
                             if area.area_type == 'PP'
                             else self._move_to_next_search_position(int(step.tag_id)))
                if searching:
                    alignment_completed = False
                    continue
            raise StepFailed(
                f"passo '{step.step_id}' (pick) falhou: {failure}"
            )

    def _execute_place_with_recovery(self, step, client, goal, tag_id, height_cm, timeout) -> None:
        with self._search_session():
            self._begin_destination_search('containers' if step.action == 'place_in_container' else 'table')
            self._execute_place_with_recovery_impl(step, client, goal, tag_id, height_cm, timeout)

    def _begin_destination_search(self, detector: str) -> None:
        """Each held cube gets a complete destination search, including safety views."""
        history = getattr(self, '_safety_search_history', {})
        for key in tuple(history):
            if key[0] == self._current_location and key[-1] == detector:
                del history[key]
        attempted = getattr(self, '_safety_search_attempts', {})
        for key in tuple(attempted):
            if key[-1] == detector:
                del attempted[key]

    def _execute_place_with_recovery_impl(
        self,
        step: Step,
        client: ActionClient,
        goal: Any,
        tag_id: int,
        height_cm: float,
        timeout: float,
    ) -> None:
        """Retry perception-based placement across table search points."""
        # AprilTag observations do not analyze free table space. Table placement
        # must try every configured point for this step. Container placement may
        # reuse only positions where container detection actually ran.
        visited: set[int] = (
            set(getattr(self, '_container_search_positions', {}).get(
                self._current_location, set()))
            if step.action == 'place_in_container' else set()
        )
        area = self._arena.service_areas[self._current_location]
        table_positions = (area.table_place_search_positions_mm
                           if area.table_place_search_positions_mm is not None
                           else self._arena.table_place_search_positions_mm)
        positions = (table_positions if step.action == 'place_on_table' and table_positions is not None
                     else self._area_pickup_config().search_positions_mm)
        container_deposit_attempts = 0
        positioned_from_memory = False
        align_container = (step.action == 'place_in_container'
                           and self._area_pickup_config().always_align_before_pick_and_container_place)
        if step.action == 'place_in_container':
            color = int(goal.container_color)
            if not align_container:
                positioned_from_memory = self._position_from_container_memory(color)
        while True:
            if align_container:
                scene = self._scene_at_current_position()
                # A positive observation still authorizes alignment here, even
                # when this search point was already visited during selection.
                positioned_from_memory = positioned_from_memory or bool(
                    scene is not None and scene.containers_observed
                    and color in scene.detected_container_colors)
            if (
                step.action == 'place_in_container'
                and not positioned_from_memory
                and (
                    self._current_observation_excludes_container(color)
                    or self._current_search_position_visited(
                        getattr(self, '_container_search_positions', {}))
                )
            ):
                self.get_logger().info(
                    f"Contêiner do passo '{step.step_id}' não localizado "
                    'nas observações da posição atual; evitando uma nova '
                    'detecção no mesmo local.'
                )
                self._mark_current_search_position(visited, positions)
                if self._move_to_next_place_search_position(step, visited, positions):
                    container_deposit_attempts = 0
                    # FollowWall may be stopped before producing any physical
                    # displacement. Re-check the measured position before
                    # spending another camera session at the same viewpoint.
                    continue
                break
            positioned_from_memory = False
            if align_container:
                self._observe_visit(
                    requested_detectors=AnalyzeScene.Goal.CONTAINERS_HSV,
                    allow_loaded_gripper=True)
                if self._current_observation_excludes_container(color):
                    self._container_observations.pop((self._current_location, color), None)
                    self._mark_current_search_position(visited, positions)
                    if self._move_to_next_place_search_position(step, visited, positions):
                        container_deposit_attempts = 0
                        continue
                    break
                self._position_from_container_memory(color)
                # PlaceInContainer captures a new scene after this alignment;
                # a missing target follows the existing search/fallback path.
            self._configure_apriltag_depth(goal)
            result = self._call_manipulation_action(
                client,
                goal,
                f"passo '{step.step_id}' ({step.action})",
                timeout,
                'place',
                tag_id,
            )
            failure = self._manipulation_failure(result)
            if failure is None:
                return
            if not result.outcome.effect_known:
                raise StepFailed(
                    f"passo '{step.step_id}' ({step.action}) deixou o estado "
                    f'físico incerto: {failure}'
                )

            known, gripper, _slots = self._world_state.snapshot()
            if known and gripper == EMPTY:
                # The gripper was opened and the logical effect was confirmed;
                # A later return failure must not deposit a second time.
                self.get_logger().warning(
                    f"Passo '{step.step_id}' confirmou o depósito antes de "
                    f'falhar durante a finalização: {failure}. O fluxo da '
                    'missão continuará.'
                )
                return
            if not known or gripper != tag_id:
                raise StepFailed(
                    f"passo '{step.step_id}' ({step.action}) não pode ser "
                    f'repetido com segurança: {failure}'
                )

            if step.action == 'place_in_container':
                container_deposit_attempts += 1
                limit = getattr(self, '_operation_max_attempts', 2)
                scene = getattr(result, 'scene_observation', None)
                detected_here = (scene is not None and scene.completed and any(
                    int(detection.color) == color for detection in scene.containers))
                if (result.outcome.code == ManipulationResult.MOTION_FAILED
                        and detected_here and container_deposit_attempts < limit):
                    # Unlike a negative/invalid observation, a failed deposit
                    # has a known target. Center using its observation, then
                    # request a fresh analysis even if this viewpoint was seen.
                    self._mark_current_search_position(visited, positions)
                    positioned_from_memory = self._position_from_container_memory(color)
                    if positioned_from_memory:
                        self.get_logger().warning(
                            f'Depósito no contêiner falhou: {failure}. '
                            f'Base centralizada; nova análise e tentativa '
                            f'{container_deposit_attempts + 1}/{limit}.')
                        continue
                if result.outcome.code in {
                        ManipulationResult.OBJECT_NOT_FOUND, ManipulationResult.NO_FREE_SPACE}:
                    # Do not reuse a remembered target rejected by this analysis.
                    getattr(self, '_container_observations', {}).pop(
                        (self._current_location, color), None)

            self.get_logger().warning(
                f"Passo '{step.step_id}' falhou na posição lateral "
                f'{self._current_lateral_position_mm:.0f} mm: {failure}. '
                'Tentando outro ponto de observação.'
            )
            self._mark_current_search_position(visited, positions)
            if self._move_to_next_place_search_position(step, visited, positions):
                container_deposit_attempts = 0
                continue
            break

        self._execute_place_fallback(step, tag_id, height_cm, timeout)

    def _execute_place_fallback(self, step: Step, tag_id: int, height_cm: float, timeout: float) -> None:
        """Release at the calibrated fallback only with a confirmed held cube."""
        known, gripper, _slots = self._world_state.snapshot()
        if not known or gripper != tag_id:
            raise StepFailed(
                f"Fallback do passo '{step.step_id}' bloqueado: "
                f'cubo {tag_id} não confirmado na garra.')
        self._last_delivery_action = 'place_on_table_fallback'
        fallback_goal = self._default_place_goal(height_cm)
        self.get_logger().warning(
            f"Nenhum destino utilizável para o passo '{step.step_id}' nas "
            'posições de busca; usando o fallback padrão de place_on_table.'
        )
        result = self._call_manipulation_action(
            self._place_table_client,
            fallback_goal,
            f"fallback do passo '{step.step_id}' (place_on_table)",
            timeout,
            'place',
            tag_id,
        )
        failure = self._manipulation_failure(result)
        known, gripper, _slots = self._world_state.snapshot()
        if known and gripper == EMPTY:
            if step.action == 'stack':
                # The new pile starts here, independently of the missing support.
                self._remember_placed_tag_viewpoint(tag_id)
                self._stack_alignment = None
                self._remember_stack_alignment(tag_id, tag_id)
                self._remember_stack_placement(tag_id, result)
            if failure is not None:
                self.get_logger().warning(
                    f"Fallback do passo '{step.step_id}' confirmou o depósito "
                    f'antes de falhar durante a finalização: {failure}. O fluxo '
                    'da missão continuará.'
                )
            return
        raise StepFailed(
            f"fallback do passo '{step.step_id}' (place_on_table) falhou: "
            f'{failure}'
        )

    def _stack_is_aligned(self, support_tag_id: int) -> bool:
        """Reuse alignment only for the next cube on this stack at the same base pose."""
        alignment = getattr(self, '_stack_alignment', None)
        return alignment is not None and (
            alignment[0] == self._current_location
            and support_tag_id in alignment[1]
            and alignment[2:] == (
                self._current_wall_distance_mm, self._current_lateral_position_mm,
            )
        )

    def _remember_stack_alignment(self, tag_id: int, support_tag_id: int) -> None:
        supports = {support_tag_id, tag_id}
        if self._stack_is_aligned(support_tag_id):
            supports.update(self._stack_alignment[1])
        self._stack_alignment = (
            self._current_location, frozenset(supports),
            self._current_wall_distance_mm, self._current_lateral_position_mm,
        )

    def _stack_previous_pose(self, support_tag_id):
        memory = getattr(self, '_last_stack_placement', None)
        if (memory is not None
                and self._current_wall_distance_mm is not None
                and memory[:4] == (
                support_tag_id, self._current_location,
                self._current_wall_distance_mm, self._current_lateral_position_mm)):
            return memory[4]
        return None

    def _remember_stack_placement(self, tag_id, result):
        pose = getattr(result, 'placed_pose', None)
        self._last_stack_placement = None
        if pose is not None and pose.header.frame_id:
            self._last_stack_placement = (
                tag_id, self._current_location, self._current_wall_distance_mm,
                self._current_lateral_position_mm, copy.deepcopy(pose),
            )

    def _execute_stack_with_search(self, step, goal, tag_id, timeout) -> None:
        try:
            with self._search_session():
                self._begin_destination_search('apriltags')
                self._execute_stack_with_search_impl(step, goal, tag_id, timeout)
        except DestinationUnavailable:
            self._execute_place_fallback(
                step, tag_id, float(self._arena.service_areas[self._current_location].height_cm), timeout)

    def _verify_first_stack_placement(self, step, goal, tag_id, timeout):
        """Check only the pile's base cube; absence preserves the Z-offset fallback."""
        for attempt in range(self._stack_first_max_retries + 1):
            self._check_canceled()
            # The reference may be hidden by the released cube. Retain its
            # last detection only when it belongs to this exact base viewpoint.
            support = self._tag_observations.get((self._current_location, step.support_tag_id))
            support_detection = (copy.deepcopy(support.detection)
                                 if support is not None and self._at_observation_point(support)
                                 else None)
            scene = self._observe_visit(requested_detectors=AnalyzeScene.Goal.APRILTAGS)
            tags = {int(tag.id): tag for tag in scene.apriltags}
            deposited = tags.get(tag_id)
            if deposited is None:
                self.get_logger().info(
                    f'Stack: tag {tag_id} ausente após o primeiro depósito; '
                    'mantendo a pose anterior para empilhar com offset em Z.')
                return
            support_detection = tags.get(step.support_tag_id, support_detection)
            if support_detection is None:
                raise StepFailed('Verificação do primeiro stack sem pose da tag de suporte na posição atual.')
            if any(tag.header.frame_id != 'arm_base_link'
                   for tag in (deposited, support_detection)):
                raise StepFailed('Verificação do primeiro stack exige tags em arm_base_link.')
            position, reference = deposited.pose.position, support_detection.pose.position
            if not all(math.isfinite(v) for v in (position.x, position.y, reference.x, reference.y)):
                raise StepFailed('Verificação do primeiro stack recebeu coordenadas inválidas.')
            distance = math.hypot(position.x - reference.x, position.y - reference.y)
            if distance <= self._stack_first_max_distance:
                return
            # Never let the misplaced cube become a remembered placement pose.
            support_aligned = self._stack_is_aligned(step.support_tag_id)
            self._last_stack_placement = None
            self._stack_alignment = None
            self._placed_tag_viewpoints.pop((self._current_location, tag_id), None)
            if attempt == self._stack_first_max_retries:
                raise StepFailed(
                    f'Primeiro cubo {tag_id} a {distance:.3f} m do suporte '
                    f'{step.support_tag_id}; limite {self._stack_first_max_distance:.3f} m '
                    f'após {attempt} correções.')
            self.get_logger().warning(
                f'Stack: primeiro cubo {tag_id} a {distance:.3f} m do suporte; '
                f'recolhendo e depositando novamente ({attempt + 1}/{self._stack_first_max_retries}).')
            # A misplaced cube does not invalidate the base's alignment with
            # the original support. Actual base movement invalidates it via
            # _update_table_position; do not realign from pickup memory here.
            if support_aligned:
                self._remember_stack_alignment(step.support_tag_id, step.support_tag_id)
            self._execute_pick(Step(f'{step.step_id}_correction_pick_{attempt + 1}',
                                    'pick', tag_id=tag_id), timeout)
            known, held, _ = self._world_state.snapshot()
            if not known or held != tag_id:
                raise StepFailed('Coleta de correção stack não confirmou o cubo na garra.')
            self._execute_stack_with_search(step, goal, tag_id, timeout)
            known, held, _ = self._world_state.snapshot()
            if not known or held != EMPTY:
                raise StepFailed('Redepósito de correção stack não confirmou garra vazia.')
            if self._last_delivery_action == 'place_on_table_fallback':
                raise StepFailed('Referência stack ausente durante correção; cubo foi para fallback.')

    def _execute_stack_with_search_impl(
        self, step: Step, goal: StackObject.Goal, tag_id: int, timeout: float,
    ) -> None:
        self._execute_tag_placement_with_search(
            step, goal, tag_id, timeout, self._stack_client, StackObject,
            int(goal.support_tag_id), precision=False,
        )

    def _execute_precision_with_search(self, step, goal, tag_id, timeout):
        try:
            with self._search_session():
                self._begin_destination_search('apriltags')
                self._execute_tag_placement_with_search(
                    step, goal, tag_id, timeout, self._place_precision_client,
                    PlaceOnPrecisionTable, int(goal.reference_tag_id), precision=True,
                )
        except DestinationUnavailable:
            self._execute_place_fallback(
                step, tag_id, float(self._arena.service_areas[self._current_location].height_cm), timeout)
        finally:
            if goal.use_front_place:
                # Its alignment cannot authorize a later top placement.
                self._pp_aligned_reference = None

    def _execute_tag_placement_with_search(
        self, step, goal, tag_id, timeout, client, action_type,
        reference_tag_id: int, *, precision: bool,
    ):
        """Use known tag locations, then search only unexamined viewpoints."""
        assert self._arena is not None
        base_config = self._area_pickup_config()
        config = (self._precision_alignment_config(goal.use_front_place) if precision else replace(
            base_config, preferred_tag_x_m=base_config.stack_preferred_tag_x_m,
            preferred_tag_y_m=base_config.stack_preferred_tag_y_m,
        ))
        original_observation = None
        destination_visited: set[int] = set()
        alignment_completed = (
            (not goal.use_front_place and self._pp_destination_is_aligned(reference_tag_id))
            if precision else self._stack_is_aligned(reference_tag_id)
        )
        if not precision and self._stack_previous_pose(reference_tag_id) is not None:
            alignment_completed = True
        if config.enabled and not alignment_completed:
            placed_viewpoint = (False if precision else
                                self._position_from_placed_tag_memory(reference_tag_id))
            if not placed_viewpoint:
                if precision:
                    original_observation = getattr(self, '_pp_reference_observations', {}).get(
                        (self._current_location, reference_tag_id))
                    if original_observation is not None:
                        wall, lateral = self._precision_memory_destination(original_observation, goal.use_front_place)
                        self._move_to_table_position(
                            wall, lateral,
                            f'alinhamento PP pela AprilTag {reference_tag_id} memorizada',
                        )
                        alignment_completed = (
                            self._current_wall_distance_mm is not None
                            and abs(self._current_wall_distance_mm - wall) <= config.wall_tolerance_mm
                            and abs(self._current_lateral_position_mm - lateral) <= config.travel_tolerance_mm
                        )
                else:
                    original_observation = self._position_from_memory(reference_tag_id)
            if (
                not placed_viewpoint
                and original_observation is None
                and (
                    (not precision and self._current_observation_excludes(reference_tag_id))
                    or (not precision and self._current_search_position_visited())
                )
            ):
                self.get_logger().info(
                    f'AprilTag {reference_tag_id} não localizada nas '
                    'observações da posição atual; evitando nova detecção '
                    'no mesmo local.'
                )
                self._mark_current_search_position(destination_visited, config.search_positions_mm)
                if not self._move_to_next_place_search_position(step, destination_visited, config.search_positions_mm):
                    raise DestinationUnavailable(
                        f"passo '{step.step_id}' ({step.action}) falhou: AprilTag "
                        f'{reference_tag_id} não apareceu nas observações e '
                        'todas as posições de busca já foram examinadas '
                        'ou bloqueadas por proteção.'
                    )
        original_fallback_pending = original_observation is not None
        # Cargo access may have moved the base; returning to the recorded
        # fallback viewpoint makes its confirmed release pose usable again.
        if not precision and self._stack_previous_pose(reference_tag_id) is not None:
            alignment_completed = True
        pp_retry_count = 0
        while True:
            self._configure_apriltag_depth(goal)
            goal.require_alignment = not alignment_completed
            if not precision:
                previous_pose = self._stack_previous_pose(reference_tag_id)
                goal.has_previous_placed_pose = previous_pose is not None
                if previous_pose is not None:
                    goal.previous_placed_pose = copy.deepcopy(previous_pose)
            result = self._call_manipulation_action(
                client, goal,
                f"passo '{step.step_id}' ({step.action})", timeout, 'place', tag_id,
            )
            failure = self._manipulation_failure(result)
            if failure is None:
                self._remember_placed_tag_viewpoint(tag_id)
                if not precision:
                    self._remember_stack_alignment(tag_id, reference_tag_id)
                    self._remember_stack_placement(tag_id, result)
                return
            if not result.outcome.effect_known:
                raise StepFailed(
                    f"passo '{step.step_id}' ({step.action}) deixou o estado físico "
                    f'incerto: {failure}'
                )

            known, gripper, _slots = self._world_state.snapshot()
            if known and gripper == EMPTY:
                self._remember_placed_tag_viewpoint(tag_id)
                if not precision:
                    self._remember_stack_alignment(tag_id, reference_tag_id)
                    self._remember_stack_placement(tag_id, result)
                self.get_logger().warning(
                    f"Passo '{step.step_id}' confirmou o depósito antes "
                    f'de falhar durante a finalização: {failure}. O fluxo da '
                    'missão continuará.'
                )
                return
            if not known or gripper != tag_id:
                raise StepFailed(
                    f"passo '{step.step_id}' ({step.action}) não pode ser repetido "
                    f'com segurança: {failure}'
                )
            if (precision and getattr(self, '_pp_organizing', False)
                    and result.outcome.code == ManipulationResult.NO_FREE_SPACE):
                # The final scene has already been merged by the action wrapper.
                # Let the organizer store the held cube and clear/replan this slot.
                raise PrecisionSlotOccupied(failure)
            if result.recovery_reason == action_type.Result.RECOVERY_ALIGNMENT_REQUIRED:
                if alignment_completed or not result.has_detected_pose:
                    if not precision or pp_retry_count >= 2:
                        raise StepFailed('Solicitação de alinhamento do depósito sem pose válida ou repetida.')
                    pp_retry_count += 1
                    self._check_canceled()
                    if not result.has_detected_pose:
                        continue  # Request a fresh snapshot rather than use an invalid pose.
                self._recover_pick(result, step, alignment_only=True, config=config)
                alignment_completed = True
                continue
            if (precision and pp_retry_count < 2 and result.outcome.code in {
                    ManipulationResult.PERCEPTION_UNAVAILABLE, ManipulationResult.MOTION_FAILED,
                    ManipulationResult.BUSY, ManipulationResult.SERVER_UNAVAILABLE}):
                pp_retry_count += 1
                self._check_canceled()
                self.get_logger().warning(
                    f'PP: repetindo depósito com cubo confirmado na garra '
                    f'(tentativa de recuperação {pp_retry_count}/2): {failure}')
                continue
            if result.outcome.code in {ManipulationResult.OBJECT_NOT_FOUND, ManipulationResult.NO_FREE_SPACE}:
                self._mark_current_search_position(
                    destination_visited,
                    config.search_positions_mm,
                )
                if original_fallback_pending:
                    original_fallback_pending = False
                    assert original_observation is not None
                    if self._return_to_original_observation(
                        reference_tag_id, original_observation
                    ):
                        alignment_completed = False
                        continue
                searching = self._move_to_next_place_search_position(
                    step, destination_visited, config.search_positions_mm)
                if searching:
                    alignment_completed = False
                    continue
                raise DestinationUnavailable(
                    f"Destino do passo '{step.step_id}' ausente após busca completa: {failure}")
            raise StepFailed(
                f"passo '{step.step_id}' ({step.action}) falhou: {failure}"
            )

    def _retreat_before_shelf_retrieve(self, area: ServiceArea) -> None:
        alignment = area.departure
        result = self._control_wall(
            alignment.distance_mm, alignment.tolerance_mm, alignment.timeout_s,
            f'recuo antes da retirada do slot em {area.area_id}',
            accept_safety_abort=False,
        )
        self._update_table_position(result)
        if (
            not result.has_valid_reading
            or self._current_wall_distance_mm is None
            or not math.isfinite(self._current_wall_distance_mm)
            or abs(self._current_wall_distance_mm - alignment.distance_mm)
            > alignment.tolerance_mm
        ):
            raise StepFailed('Recuo para retirada do slot na SH não confirmado.')

    def _align_for_shelf_placement(self, area: ServiceArea) -> None:
        assert self._arena is not None
        alignment = (
            area.shelf_place_alignment or self._arena.shelf_place_alignment_defaults
        )
        result = self._control_wall(
            alignment.distance_mm, alignment.tolerance_mm, alignment.timeout_s,
            f'alinhamento antes do depósito em {area.area_id}',
            accept_safety_abort=False,
        )
        self._update_table_position(result)
        if (
            not result.has_valid_reading
            or self._current_wall_distance_mm is None
            or not math.isfinite(self._current_wall_distance_mm)
            or abs(self._current_wall_distance_mm - alignment.distance_mm)
            > alignment.tolerance_mm
        ):
            raise StepFailed('Distância de alinhamento para depósito na SH não confirmada.')

    def _restore_shelf_observation_distance(self, area: ServiceArea) -> None:
        alignment = area.alignment
        result = self._run_area_motion(
            self._prepare_for_pick_observation,
            lambda: self._control_wall(
                alignment.distance_mm, alignment.tolerance_mm, alignment.timeout_s,
                f'retorno à distância padrão após depósito em {area.area_id}',
                accept_safety_abort=False,
            )
        )
        self._update_table_position(result)
        if (
            not result.has_valid_reading
            or self._current_wall_distance_mm is None
            or not math.isfinite(self._current_wall_distance_mm)
            or abs(self._current_wall_distance_mm - alignment.distance_mm)
            > alignment.tolerance_mm
        ):
            raise StepFailed('Retorno à distância padrão da SH não confirmado.')

    def _unobserved_container_retrieve(self, scheduler, state, observations):
        choice = scheduler.select(state, observations, self._current_lateral_position_mm,
                                  allow_unobserved=True)
        if choice is not None and choice.step.action == 'retrieve':
            if any(c.task_id == choice.task_id and c.step.action == 'place_in_container'
                   for c in scheduler.viable_choices(choice.next_state)):
                return choice
        return None

    @staticmethod
    def _scheduler_search_tag(scheduler, state):
        """Return an actual pending tag target; containers never imply tag 0."""
        choices = scheduler.viable_choices(state)
        tasks = [c.step for c in choices]
        for choice in choices:
            if choice.step.action == 'retrieve':
                tasks.extend(c.step for c in scheduler.viable_choices(choice.next_state)
                             if c.task_index is not None)
        for task in tasks:
            if task.action == 'pick':
                return task.tag_id
            if task.action == 'stack':
                return task.support_tag_id
            if task.action == 'place_on_precision_table':
                return task.reference_tag_id
        return None

    def _next_slot_movement(self, scheduler, choice, plan: Plan) -> SlotMovement | None:
        """Look ahead for base motion without assuming that cargo already moved."""
        observations = self._scheduler_observations()
        following = scheduler.select(
            choice.next_state, observations, self._current_lateral_position_mm)
        config = self._area_pickup_config()
        if following is None:
            # A fresh observation must precede any new destination decision.
            if (choice.step.action != 'store' or not config.enabled
                    or not self._current_scene_observed()
                    or getattr(self, '_search_phase', 0)
                    or self._scheduler_search_tag(scheduler, choice.next_state) is None
                    or self._unobserved_container_retrieve(
                        scheduler, choice.next_state, observations) is not None):
                return None
            visited = self._visited_search_positions.get(self._current_location, set())
            blocked = self._blocked_search_positions.get(self._current_location, set())
            candidates = [p for p in config.search_positions_mm
                          if p not in visited and p not in blocked
                          and not self._search_position_blocked(
                              self._arena.service_areas[self._current_location].alignment.distance_mm, p)]
            if not candidates:
                return None
            lateral = candidates[0]
            return SlotMovement(
                self._arena.service_areas[self._current_location].alignment.distance_mm,
                lateral)
        step = following.step
        if step.action == 'depart':
            next_visit = following.next_state.visit
            target = (plan.visits[next_visit].target if next_visit < len(plan.visits)
                      else 'finish' if plan.finish else None)
            if target is None:
                return None
            departure = self._arena.service_areas[self._current_location].departure
            return SlotMovement(departure.distance_mm, departure.lateral_position_mm, True)
        if not config.enabled:
            return None
        if step.action == 'place_in_container':
            color = (PlaceInContainer.Goal.RED if step.container_color == 'red'
                     else PlaceInContainer.Goal.BLUE)
            memory = self._container_observations.get((self._current_location, color))
            return (SlotMovement(*self._container_memory_destination(memory))
                    if memory is not None else None)
        if step.action not in {'pick', 'stack', 'place_on_precision_table'}:
            return None
        tag = (step.reference_tag_id if step.action == 'place_on_precision_table'
               else step.support_tag_id if step.action == 'stack' else step.tag_id)
        if step.action == 'stack':
            if self._stack_is_aligned(tag):
                return None
            viewpoint = self._placed_tag_viewpoints.get((self._current_location, tag))
            if viewpoint is not None:
                return SlotMovement(*viewpoint)
        memory = ((self._pp_reference_observations if step.action == 'place_on_precision_table'
                   else self._tag_observations).get((self._current_location, tag)))
        if step.action == 'place_on_precision_table' and memory is not None:
            use_front = self._cube_from_shelf(
                choice.step.slot_id if choice.step.action == 'retrieve' else None)
            destination = (self._precision_memory_destination(memory, True) if use_front
                           else self._precision_memory_destination(memory))
            return SlotMovement(*destination)
        return (SlotMovement(memory.pickup_wall_distance_mm, memory.pickup_lateral_position_mm)
                if memory is not None else None)

    def _slot_movement_is_opposite(self, slot_id: str, movement: SlotMovement) -> bool:
        # FollowWall defines positive travel as right and negative travel as left.
        slot_direction = {'left': -1, 'right': 1}.get(slot_id)
        if slot_direction is None or self._current_wall_distance_mm is None:
            return False
        lateral = (movement.lateral_position_mm if movement.departure
                   else self._clamp_lateral_position(movement.lateral_position_mm))
        travel = round(lateral - self._current_lateral_position_mm)
        tolerance = (self._arena.service_areas[self._current_location].departure.tolerance_mm
                     if movement.departure else self._area_pickup_config().travel_tolerance_mm)
        return abs(travel) > tolerance and travel * slot_direction < 0

    def _slot_movement_can_overlap(self, slot_id, movement):
        if self._current_wall_distance_mm is None:
            return False
        config = self._async_motion_config()
        area = self._arena.service_areas[self._current_location]
        if movement.departure:
            if not config.approach_departure_enabled:
                return False
            tolerance = area.departure.tolerance_mm
            lateral = movement.lateral_position_mm
        else:
            if config.table_mode == 'disabled':
                return False
            if config.table_mode == 'opposite_sides':
                return self._slot_movement_is_opposite(slot_id, movement)
            tolerance = self._area_pickup_config().travel_tolerance_mm
            lateral = self._clamp_lateral_position(movement.lateral_position_mm)
        return (abs(lateral - self._current_lateral_position_mm) > tolerance or
                abs(movement.wall_distance_mm - self._current_wall_distance_mm) >
                (area.departure.tolerance_mm if movement.departure else self._area_pickup_config().wall_tolerance_mm))

    def _execute_slot_with_movement(
        self, step, client, goal, timeout, tag_id, movement: SlotMovement,
    ) -> Any:
        ready = threading.Event()
        finished = threading.Event()
        results = []

        def feedback(message):
            # Both cargo actions publish APPROACHING only after their safe waypoint.
            if message.feedback.status.phase == ManipulationFeedback.APPROACHING:
                ready.set()

        def transfer():
            try:
                result = self._call_manipulation_action(
                    client, goal, f"passo '{step.step_id}' ({step.action})",
                    timeout, step.action, tag_id, step.slot_id,
                    feedback_callback=feedback,
                )
                failure = self._manipulation_failure(result)
                if failure is not None:
                    raise StepFailed(f"passo '{step.step_id}' ({step.action}) falhou: {failure}")
                if not self._world_state.snapshot()[0]:
                    raise StepFailed('Efeito da transferência no slot não confirmado; carga incerta.')
                results.append(result)
            finally:
                finished.set()

        def move():
            while not ready.wait(0.05):
                self._check_canceled()
                if finished.is_set():
                    return
            self._check_canceled()
            if finished.is_set():
                return
            if movement.departure:
                self._depart_service_area(slot_overlap=True)
            else:
                config = self._area_pickup_config()
                lateral = self._clamp_lateral_position(movement.lateral_position_mm)
                travel = round(lateral - self._current_lateral_position_mm)
                control = (self._control_wall_at_table_position if lateral == 0
                           else self._control_wall)
                position = ({'lateral_position_mm': lateral} if lateral == 0
                            else {'travel_distance_mm': travel})
                result = control(
                    movement.wall_distance_mm, config.wall_tolerance_mm, config.timeout_s,
                    f'deslocamento durante {step.action} no slot {step.slot_id}',
                    **position,
                    travel_tolerance_mm=config.travel_tolerance_mm,
                    alignment_recovery_distance_mm=0,
                    accept_safety_abort=True,
                )
                self._update_table_position(result)
                self._remember_blocked_search_destination(lateral, travel)

        self._run_with_manipulator_prepare(transfer, move)
        return results[0]

    def _execute_manipulation(
        self, step: Step, slot_movement: SlotMovement | None = None
    ) -> None:
        if step.action != 'pick':
            self._direct_pick_observation = None
        if step.action not in {'stack', 'retrieve', 'store'}:
            self._stack_alignment = None
        assert self._arena is not None
        area = self._arena.service_areas[self._current_location]
        timeout = self._manipulation_timeout()
        if step.action == 'pick':
            self._execute_pick(step, timeout)
            return
        try:
            if step.action == 'store':
                tag_id = self._world_state.require_gripper_object()
                slot_id = str(step.slot_id)
                self._world_state.validate_store(tag_id, slot_id)
                goal = StoreObject.Goal()
                goal.slot_id = slot_id
                goal.prepare_retrieve = step.prepare_retrieve
                client = self._store_client
                transition = 'store'
            elif step.action == 'retrieve':
                slot_id = str(step.slot_id)
                tag_id = self._world_state.require_slot_object(slot_id)
                self._world_state.validate_retrieve(tag_id, slot_id)
                goal = RetrieveObject.Goal()
                goal.slot_id = slot_id
                client = self._retrieve_client
                transition = 'retrieve'
            else:
                slot_id = ''
                tag_id = self._world_state.require_gripper_object()
                if step.tag_id is not None and tag_id != step.tag_id:
                    raise StateConflict(f'A entrega exige {step.tag_id}, mas a garra contém {tag_id}.')
                if step.possible_tag_ids and (
                    tag_id not in step.possible_tag_ids
                    or self._world_state.gripper_color() != step.tag_color
                ):
                    raise StateConflict('Entrega exige uma tag candidata com a cor solicitada confirmada.')
                self._last_delivery_action = step.action
                self._world_state.validate_place(tag_id)
                transition = 'place'
                if step.action == 'place_on_table':
                    goal = PlaceOnTable.Goal()
                    self._configure_table_wall_distances(goal)
                    self._configure_observation_goal(goal)
                    self._configure_apriltag_depth(goal)
                    goal.ws_height_cm = float(area.height_cm)
                    client = self._place_table_client
                elif step.action == 'place_in_container':
                    goal = PlaceInContainer.Goal()
                    self._configure_observation_goal(goal)
                    goal.ws_height_cm = float(area.height_cm)
                    goal.container_color = (
                        PlaceInContainer.Goal.RED
                        if step.container_color == 'red'
                        else PlaceInContainer.Goal.BLUE
                    )
                    client = self._place_container_client
                elif step.action == 'stack':
                    goal = StackObject.Goal()
                    self._configure_observation_goal(goal)
                    self._configure_apriltag_depth(goal)
                    goal.support_tag_id = int(step.support_tag_id)
                    goal.ws_height_cm = float(area.height_cm)
                    client = self._stack_client
                elif step.action == 'place_on_precision_table':
                    if area.area_type != 'PP':
                        raise ConfigurationError('place_on_precision_table exige área PP.')
                    goal = PlaceOnPrecisionTable.Goal()
                    self._configure_observation_goal(goal)
                    self._configure_apriltag_depth(goal)
                    goal.reference_tag_id = int(step.reference_tag_id)
                    goal.require_empty_slot = getattr(self, '_pp_organizing', False)
                    goal.held_tag_id = int(tag_id)
                    goal.use_front_place = self._cube_from_shelf()
                    goal.occupancy_radius_m = self._arena.precision_perception.occupancy_radius_m
                    goal.ws_height_cm = float(area.height_cm)
                    client = self._place_precision_client
                elif step.action == 'place_on_shelf':
                    goal = PlaceOnShelf.Goal()
                    client = self._place_shelf_client
                else:
                    raise ConfigurationError(
                        f'Operação não implementada: {step.action}.'
                    )
        except StateConflict as error:
            raise StepFailed(
                f"passo '{step.step_id}' ({step.action}) bloqueado pelo estado: "
                f'{error}'
            ) from error

        if transition == 'place' and area.area_type == 'SH' and step.action != 'stack':
            self._align_for_shelf_placement(area)

        if step.action in {'place_on_table', 'place_in_container'}:
            self._execute_place_with_recovery(
                step, client, goal, tag_id, float(area.height_cm), timeout
            )
            return

        if step.action == 'stack':
            first_cube = (self._current_location, step.support_tag_id) not in self._placed_tag_viewpoints
            self._execute_stack_with_search(step, goal, tag_id, timeout)
            if first_cube and self._last_delivery_action != 'place_on_table_fallback':
                self._verify_first_stack_placement(step, goal, tag_id, timeout)
            return
        if step.action == 'place_on_precision_table':
            self._execute_precision_with_search(step, goal, tag_id, timeout)
            if self._last_delivery_action != 'place_on_table_fallback':
                self._verify_precision_placement(step, tag_id, timeout)
            return

        shelf_retrieve = transition == 'retrieve' and area.area_type == 'SH'
        if shelf_retrieve:
            self._retreat_before_shelf_retrieve(area)
        if transition in {'store', 'retrieve'}:
            self._retreat_from_lateral_wall_before_slot_access(slot_id, transition)
        if (not shelf_retrieve and slot_movement is not None and transition in {'store', 'retrieve'}
                and self._slot_movement_can_overlap(slot_id, slot_movement)):
            result = self._execute_slot_with_movement(
                step, client, goal, timeout, tag_id, slot_movement)
        else:
            result = self._call_manipulation_action(
                client, goal, f"passo '{step.step_id}' ({step.action})",
                timeout, transition, tag_id, slot_id,
            )
        failure = self._manipulation_failure(result)
        if failure is not None:
            raise StepFailed(
                f"passo '{step.step_id}' ({step.action}) falhou: {failure}"
            )
        if shelf_retrieve:
            self._prepare_for_pick_observation()
        if step.action == 'place_on_shelf' and area.area_type == 'SH':
            self._restore_shelf_observation_distance(area)

    def _execute_step(
        self, step: Step, slot_movement: SlotMovement | None = None
    ) -> None:
        if step.action != 'pick':
            self._direct_pick_observation = None
        if step.action in {'navigate', 'finish'}:
            self._stack_alignment = None
            self._pp_aligned_reference = None
        if step.action == 'navigate':
            assert step.target is not None
            self._publish_navigation_target(step.target)
            try:
                self._navigate(step.target)
            finally:
                self._publish_navigation_target('')
        elif step.action == 'finish':
            self._publish_navigation_target('finish')
            try:
                self._navigate('finish')
            finally:
                self._publish_navigation_target('')
        else:
            if slot_movement is None:
                self._execute_manipulation(step)
            else:
                self._execute_manipulation(step, slot_movement)

    def _observe_visit(self, *, requested_detectors: int | None = None,
                       allow_loaded_gripper: bool = False) -> SceneObservation:
        """Observe without requesting any particular object or physical pick."""
        known, gripper, _slots = self._world_state.snapshot()
        if not known or (gripper != EMPTY and not allow_loaded_gripper):
            raise StepFailed('Observação de seleção requer garra vazia e carga conhecida.')
        if gripper != EMPTY:
            self._prepare_for_pick_observation(gripper_loaded=True)
        else:
            self._prepare_for_pick_observation()
        goal = AnalyzeScene.Goal()
        self._configure_apriltag_depth(goal)
        goal.requested_detectors = AnalyzeScene.Goal.APRILTAGS | AnalyzeScene.Goal.CONTAINERS_HSV
        if requested_detectors is not None:
            goal.requested_detectors = requested_detectors
        elif self._is_precision_area():
            goal.requested_detectors = AnalyzeScene.Goal.APRILTAGS
        goal.duration = self._duration(2.0)
        goal.work_surface_height_m = self._arena.service_areas[self._current_location].height_cm / 100.0
        result = self._call_action(self._vision_client, goal, 'observação da visita',
                                   self._manipulation_timeout())
        if result.frames_processed == 0:
            raise StepFailed(
                'Observação sem imagens processadas: '
                f'frames=0, frames_with_base_transform={result.frames_with_base_transform}.')
        if result.frames_with_base_transform == 0:
            raise StepFailed(
                'Observação com imagens processadas, mas sem TF válido para a base: '
                f'frames={result.frames_processed}, frames_with_base_transform=0.')
        scene = SceneObservation()
        scene.completed = True
        scene.requested_detectors = goal.requested_detectors
        scene.apriltags = result.best_apriltags_base
        scene.containers = result.best_containers_base
        # Negative observations invalidate memories at this same viewpoint.
        visible_object_ids = {int(tag.id) for tag in scene.apriltags}
        if self._is_precision_area():
            from .precision_perception import split_detections
            _refs, _objects = split_detections(scene.apriltags, self._pp_reference_ids())
            visible_object_ids = set(_objects)
        for key, memory in list(self._tag_observations.items()):
            if (goal.requested_detectors & AnalyzeScene.Goal.APRILTAGS
                    and key[0] == self._current_location
                    and abs(memory.wall_distance_mm - self._current_wall_distance_mm) <= 1
                    and abs(memory.lateral_position_mm - self._current_lateral_position_mm) <= 1
                    and key[1] not in visible_object_ids):
                del self._tag_observations[key]
        for key, memory in list(self._container_observations.items()):
            if (goal.requested_detectors & AnalyzeScene.Goal.CONTAINERS_HSV
                    and key[0] == self._current_location
                    and abs(memory.wall_distance_mm - self._current_wall_distance_mm) <= 1
                    and abs(memory.lateral_position_mm - self._current_lateral_position_mm) <= 1
                    and key[1] not in {int(container.color) for container in scene.containers}):
                del self._container_observations[key]
        class ObservationResult:
            scene_observation = scene
        self._remember_scene_observations(ObservationResult())
        self._direct_pick_observation = self._last_table_observation if gripper == EMPTY else None
        return scene

    def _scheduler_observed_together(self):
        scene = self._scene_at_current_position()
        return (scene.detected_tag_ids if scene is not None and scene.apriltags_observed
                else frozenset())

    def _scheduler_observations(self):
        observations = {('tag', tag): memory.lateral_position_mm
                        for (area, tag), memory in self._tag_observations.items()
                        if area == self._current_location}
        observations.update({('reference', tag): memory.lateral_position_mm
                             for (area, tag), memory in
                             getattr(self, '_pp_reference_observations', {}).items()
                             if area == self._current_location})
        observations.update({('container', 'red' if color == PlaceInContainer.Goal.RED else 'blue'):
                             memory.lateral_position_mm
                             for (area, color), memory in self._container_observations.items()
                             if area == self._current_location})
        observations.update({('tag', tag): lateral
                             for (area, tag), (_wall, lateral) in self._placed_tag_viewpoints.items()
                             if area == self._current_location})
        return observations

    def _report_scheduled_operation(self, goal_handle, plan, step, task_id, description):
        self._failed_step_id = task_id
        self._current_step_index = self._completed_steps
        self._active_world_operation = step.action
        self._live_operation_tracker().decided(step.action)
        self._publish_world_state()
        self._feedback(goal_handle, self._completed_steps, max(plan.total_steps, self._completed_steps + 1),
                       replace(step, step_id=task_id), description)

    def _run_plan(self, goal_handle, plan: Plan) -> None:
        from .precision_perception import reference_ids_by_area
        self._pp_reference_ids_by_area = reference_ids_by_area(plan)
        self._mission_failures = []
        self._task_attempts = {}
        self._pending_precision_placements = {}
        self._precision_correction_active = False
        scheduler = Scheduler(plan, tuple(self._world_state.snapshot()[2]), self._check_canceled)
        self._required_color_tags = {tag for visit in plan.visits for task in visit.tasks
                                     for tag in task.possible_tag_ids}
        state = scheduler.initial_state
        if not scheduler.feasible(state):
            raise ConfigurationError(scheduler.infeasibility_reason(state))
        retry_visits = set()
        visited_service_areas = set()
        if self._current_location in self._arena.service_areas:
            visited_service_areas.add(self._current_location)
        pp_occupancy = {}
        recovery_rounds = getattr(self, '_mission_recovery_rounds', 1)
        fallback_failures = set()
        for recovery_round in range(recovery_rounds + 1):
            state, retry_visits = self._run_route(
                goal_handle, plan, scheduler, state, retry_visits, pp_occupancy,
                fallback_failures, visited_service_areas, recovery=bool(recovery_round))
            if recovery_round:
                self._recover_precision_placements(goal_handle, plan)
            if not self._mission_failures:
                break
            if (not plan.finish and not self._precision_pending()) or recovery_round >= recovery_rounds:
                return
            pending = scheduler.skipped_mask & ~scheduler.fallback_mask
            if not pending and not retry_visits and not self._precision_pending():
                return
            # Preserve failures with no executable recovery (e.g. a fallback
            # deposit). Confirmed transfers and stack tops remain untouched.
            task_ids = {task.step_id for index, (_vi, task, _group) in enumerate(scheduler.tasks)
                        if pending & (1 << index)}
            retry_ids = task_ids | {plan.visits[vi].visit_id for vi in retry_visits}
            self._mission_failures = [failure for failure in self._mission_failures
                                      if failure[0] not in retry_ids or failure in fallback_failures]
            state = scheduler.retry_pending(state)
            self._task_attempts.clear()
            self._visited_search_positions.clear()
            self._container_search_positions.clear()
            self.get_logger().warning(
                f'Retomando tarefas pendentes antes do finish '
                f'(rodada {recovery_round + 1}/{recovery_rounds}).')
        if self._mission_failures:
            return
        if plan.finish:
            step = Step('finish', 'finish')
            self._report_scheduled_operation(goal_handle, plan, step, 'finish', 'Navegando para finish')
            error = self._retry_operation(lambda: self._execute_step(step), 'finish')
            if error is None:
                self._completed_steps += 1
            else:
                self._record_mission_failure(step, error)

    def _run_route(self, goal_handle, plan, scheduler, state, retry_visits,
                   pp_occupancy, fallback_failures, visited_service_areas, *, recovery=False):
        """Run pending work using the current confirmed inventory and task effects."""
        failed_visits = set()
        while not scheduler.complete(state):
            visit = plan.visits[state.visit]
            if recovery and not (scheduler.masks[state.visit] & ~state.done
                                 or state.visit in retry_visits):
                state = replace(state, visit=state.visit + 1)
                continue
            # Failed objects can leave a later visit without pending work.
            # Preserve the first arrival and explicit navigation-only visits.
            if ((scheduler.recovering or recovery) and (visit.tasks or recovery)
                    and not scheduler.masks[state.visit] & ~state.done
                    and visit.pp_final_state is None
                    and visit.target in visited_service_areas):
                self.get_logger().info(
                    f'Ignorando visita {visit.visit_id} sem tarefas pendentes: '
                    f'{visit.target} já foi visitada nesta missão.')
                state = replace(state, visit=state.visit + 1)
                continue
            starts_here = (
                not recovery
                and state.visit == 0
                and visit.target == plan.initial_location
                and visit.target == self._current_location
                and visit.target in self._arena.service_areas
            )
            nav = Step(visit.visit_id, 'align' if starts_here else 'navigate',
                       target=visit.target)
            description = (f'Alinhando em {visit.target} (local inicial)'
                           if starts_here else f'Navegando para {visit.target}')
            self._report_scheduled_operation(goal_handle, plan, nav, visit.visit_id,
                                             description)
            operation = (lambda: self._arrive_at_target(visit.target)) if starts_here else (
                lambda: self._execute_step(nav))
            error = self._retry_operation(operation, nav.step_id)
            # Arrival remains a physical fact if subsequent alignment fails.
            if (visit.target in self._arena.service_areas
                    and (error is None or self._current_location == visit.target)):
                visited_service_areas.add(visit.target)
            if error is not None:
                failed_visits.add(state.visit)
                self._record_mission_failure(nav, error)
                state = self._skip_visit_work(scheduler, state, error)
                state = replace(state, visit=state.visit + 1)
                continue
            self._completed_steps += 1
            if visit.pp_final_state is not None and visit.pp_start_state is None:
                failures_before_pp = set(self._mission_failures)
                try:
                    with self._search_session():
                        self._run_precision_organization(goal_handle, plan, visit)
                except (MissionCanceled, ActionUncertain, RetrieveFailed):
                    raise
                except Exception as error:
                    if not self._world_state.snapshot()[0]:
                        raise StepFailed('PP: estado físico incerto; movimentos suspensos.') from error
                    self._record_mission_failure(Step(visit.visit_id, 'organize_precision'), error)
                    self._retain_failed_held_object(goal_handle, plan, visit)
                    scheduler.recovering = True
                tilt_failure_ids = {self._precision_failure_id(*key)
                                    for key in self._precision_pending()}
                if any(failure not in failures_before_pp and failure[0] not in tilt_failure_ids
                       for failure in self._mission_failures):
                    failed_visits.add(state.visit)
                    scheduler.recovering = True
                    for tag in getattr(self, '_pp_failed_tags', set()):
                        state, removed = scheduler.abandon(state, tag, visit.target)
                        if removed:
                            self._record_mission_failure(
                                Step(visit.visit_id, 'organize_precision', tag_id=tag),
                                'Dependências de objeto abandonado na PP.', removed)
                known, held, cargo = self._world_state.snapshot()
                if not known:
                    raise StepFailed('PP: estado da carga não confirmado ao encerrar a visita.')
                held_source, slot_sources = self._world_state.inventory_sources()
                state = replace(state, visit=state.visit + 1, gripper=held,
                                gripper_source=held_source,
                                slots=tuple(cargo[slot] for slot in scheduler.slot_ids),
                                slot_sources=tuple(slot_sources[slot] for slot in scheduler.slot_ids))
                if not scheduler.recovering and not scheduler.feasible(state):
                    raise StepFailed('Carga restante após PP impede as próximas tarefas.')
                continue
            # PP role classification is independent of container detection.
            # Keep tag-only scans for slot organization, but include HSV whenever
            # this visit can deliver to a container, regardless of area type.
            visit_detectors = AnalyzeScene.Goal.APRILTAGS
            if (not self._is_precision_area()
                    or any(task.action == 'place_in_container' for task in visit.tasks)):
                visit_detectors |= AnalyzeScene.Goal.CONTAINERS_HSV
            pp_slots = (pp_occupancy.setdefault(state.visit, dict(visit.pp_start_state))
                        if visit.pp_start_state is not None else None)
            with self._search_session():
                while state.visit < len(plan.visits) and plan.visits[state.visit] is visit:
                    self._check_canceled()
                    known, gripper, slots = self._world_state.snapshot()
                    if (not known or gripper != state.gripper
                            or tuple(slots[slot] for slot in scheduler.slot_ids) != state.slots):
                        raise StepFailed('Carga física confirmada diverge do escalonador.')
                    scheduler.set_tag_colors(self._world_state.object_colors())
                    viable = scheduler.viable_choices(state)
                    if not viable:
                        state = self._skip_visit_work(scheduler, state, StepFailed(
                            f'Visita {visit.visit_id} bloqueada pela carga ou suportes.'))
                        # With failed cargo retained, a visit may contain no executable task.
                        state = replace(state, visit=state.visit + 1)
                        break
                    choice = scheduler.select(state, self._scheduler_observations(),
                                              self._current_lateral_position_mm,
                                              observed_together=self._scheduler_observed_together())
                    if choice is None:
                        if gripper != EMPTY:
                            raise StepFailed(f'Visita {visit.visit_id}: garra bloqueada.')
                        if not self._current_scene_observed(visit_detectors):
                            error = self._retry_operation(
                                lambda: self._observe_visit(requested_detectors=visit_detectors),
                                f'Percepção em {visit.visit_id}')
                            if error is not None:
                                state = self._skip_visit_work(scheduler, state, error)
                                continue
                            continue
                        self._failed_step_id = min((c.task_id for c in viable if c.task_id),
                                                   default=visit.visit_id)
                        # An unseen delivery destination belongs to the delivery's
                        # own detector/recovery. Do not search for unrelated tags
                        # before retrieving its already collected object.
                        choice = self._unobserved_container_retrieve(
                            scheduler, state, self._scheduler_observations())
                        if choice is None:
                            search_tag = self._scheduler_search_tag(scheduler, state)
                            if search_tag is not None and self._area_pickup_config().enabled:
                                moved = []
                                error = self._retry_operation(lambda: moved.append(
                                    self._move_to_next_search_position(search_tag)),
                                    f'Busca da tag {search_tag}')
                                if error is not None:
                                    state = self._abandon_scheduled_object(scheduler, state,
                                        Step(self._failed_step_id, 'pick', tag_id=search_tag), error)
                                    continue
                                if moved[-1]:
                                    # The next iteration observes the new position with bounded retries.
                                    continue
                            # Other delivery actions retain their existing recovery
                            # after the relevant tag search has been exhausted.
                            choice = scheduler.select(state, self._scheduler_observations(),
                                                      self._current_lateral_position_mm,
                                                      allow_unobserved=True,
                                                      observed_together=self._scheduler_observed_together())
                            if choice is None:
                                state = self._skip_visit_work(scheduler, state, StepFailed(
                                    f'Visita {visit.visit_id}: objetos pendentes não encontrados após busca.'))
                                continue
                    if choice.step.action == 'skip':
                        state = choice.next_state
                        continue
                    if choice.step.action == 'depart':
                        if (pp_slots is not None and pp_slots != dict(visit.pp_final_state)
                                and not scheduler.recovering):
                            raise StepFailed(f'Visita {visit.visit_id}: organização PP não alcançou final_state.')
                        state = choice.next_state
                        break
                    task_id = choice.task_id or next(
                        (task.step_id for index, (vi, task, _group) in enumerate(scheduler.tasks)
                         if vi == state.visit and not state.done & (1 << index)), visit.visit_id)
                    description = f'{choice.step.action}: tag {choice.step.tag_id} em {visit.target}'
                    self._report_scheduled_operation(goal_handle, plan, choice.step, task_id, description)
                    self._flexible_pick = choice.step.action == 'pick'
                    try:
                        step = replace(choice.step, step_id=task_id)
                        def execute():
                            executable = step
                            if pp_slots is not None:
                                if step.action == 'pick' and pp_slots.get(step.reference_tag_id) != step.tag_id:
                                    raise StepFailed(f'Organização PP: cubo {step.tag_id} não está no alojamento esperado.')
                                if step.action == 'place_on_precision_table' and (
                                    step.reference_tag_id not in pp_slots or pp_slots[step.reference_tag_id] is not None
                                ):
                                    raise StepFailed(f'Organização PP: alojamento {step.reference_tag_id} não está vazio.')
                            if step.action == 'store':
                                following = scheduler.select(
                                    choice.next_state, self._scheduler_observations(),
                                    self._current_lateral_position_mm, allow_unobserved=True,
                                    observed_together=self._scheduler_observed_together())
                                if (following is not None and following.step.action == 'retrieve'
                                        and following.step.slot_id == step.slot_id):
                                    executable = replace(step, prepare_retrieve=True)
                            movement = (self._next_slot_movement(scheduler, choice, plan)
                                        if step.action in {'store', 'retrieve'} else None)
                            if movement is None:
                                self._execute_step(executable)
                            else:
                                self._execute_step(executable, slot_movement=movement)
                        retry_key = (state.visit, choice.task_index, step.action, step.tag_id, step.slot_id)
                        if step.action == 'retrieve':
                            error = self._retry_retrieve(
                                execute, step, expected=choice.next_state, key=retry_key)
                        else:
                            error = self._retry_operation(
                                execute, description, expected=choice.next_state,
                                key=retry_key, yield_missing=True,
                                before_retry=lambda: self._refresh_failed_step(step))
                        if error is not None:
                            state = self._abandon_scheduled_object(scheduler, state, step, error)
                            continue
                    except TaskNotFound:
                        continue
                    finally:
                        self._flexible_pick = False
                    known, gripper, slots = self._world_state.snapshot()
                    expected = choice.next_state
                    if (not known or gripper != expected.gripper
                            or tuple(slots[slot] for slot in scheduler.slot_ids) != expected.slots):
                        raise StepFailed(f'Tarefa {task_id}: efeito físico esperado não confirmado.')
                    actual_action = getattr(self, '_last_delivery_action', None) or choice.step.action
                    semantic_fallback = (actual_action == 'place_on_table_fallback'
                                         and choice.step.action in {'stack', 'place_on_precision_table'})
                    if semantic_fallback:
                        choice = scheduler.accept_fallback(state, choice)
                        self._record_mission_failure(
                            replace(choice.step, step_id=task_id),
                            'Destino ausente após busca completa; cubo depositado no fallback.')
                        fallback_failures.add(self._mission_failures[-1])
                    if pp_slots is not None:
                        # Update slot occupancy only after confirming the physical transfer.
                        if choice.step.action == 'pick':
                            pp_slots[choice.step.reference_tag_id] = None
                        elif choice.step.action == 'place_on_precision_table' and not semantic_fallback:
                            pp_slots[choice.step.reference_tag_id] = choice.step.tag_id
                    if choice.task_index is not None:
                        self._completed_steps += 1
                        if choice.step.action != 'pick':
                            self._delivery_outcomes.append(DeliveryOutcome(
                                task_id, choice.step.tag_id, visit.target, choice.step.action,
                                actual_action,
                                choice.step.container_color if actual_action == 'place_in_container' else None,
                                choice.step.support_tag_id if actual_action == 'stack' else None,
                                choice.step.reference_tag_id if actual_action == 'place_on_precision_table' else None))
                            self._feedback(goal_handle, self._completed_steps - 1, plan.total_steps,
                                           replace(choice.step, step_id=task_id),
                                           f'Entrega confirmada: tag {choice.step.tag_id}, {actual_action} em {visit.target}')
                    state = choice.next_state
        return state, failed_visits

    def _load_goal_files(self, plan_id: str) -> tuple[Arena, Plan]:
        if not PLAN_ID_PATTERN.fullmatch(plan_id):
            raise ConfigurationError(
                f'plan_id {plan_id!r} inválido: use o nome do arquivo YAML sem extensão, '
                'começando por letra ou número e contendo apenas letras ASCII, '
                'números, hífen ou sublinhado.')
        arena_path = Path(str(self.get_parameter('arena_file').value))
        plans_root = Path(
            str(self.get_parameter('plans_directory').value)
        ).resolve()
        plan_path = plans_root / f'{plan_id}.yaml'
        arena = load_arena(arena_path)
        plan = load_plan(plan_path, cargo_capacity=len(self._world_state.snapshot()[2]))
        if plan.plan_id != plan_id:
            raise ConfigurationError(
                f"O arquivo solicitado como '{plan_id}' declara plan_id "
                f"'{plan.plan_id}'."
            )
        validate_plan(plan, arena, tuple(self._world_state.snapshot()[2]), self._check_canceled)
        return arena, plan

    def _feedback(
        self,
        goal_handle: Any,
        index: int,
        total: int,
        step: Step,
        description: str,
    ) -> None:
        feedback = ExecuteMission.Feedback()
        feedback.current_step_index = index
        feedback.total_steps = max(total, index + 1)
        feedback.step_id = step.step_id
        feedback.operation = step.action
        feedback.description = description
        try:
            goal_handle.publish_feedback(feedback)
        except Exception as error:
            self.get_logger().warning(f'Falha ao publicar feedback da missão: {error}')

    @staticmethod
    def _result(
        goal_handle: Any,
        code: int,
        completed_steps: int,
        failed_step_id: str,
        message: str,
    ) -> ExecuteMission.Result:
        result = ExecuteMission.Result()
        result.code = code
        result.completed_steps = completed_steps
        result.failed_step_id = failed_step_id
        result.message = message
        if code == ExecuteMission.Result.SUCCESS:
            goal_handle.succeed()
        elif code == ExecuteMission.Result.CANCELED:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return result

    def _initialize_localization(self, arena: Arena, target: str) -> None:
        """Publish the arena pose just like RViz's 2D Pose Estimate."""
        if not target:
            return
        if not arena.has_target(target):
            choices = ', '.join(['start', 'finish', *sorted(arena.service_areas)])
            raise ConfigurationError(f'start_pose {target!r} inválido; opções: {choices}.')
        pose = arena.pose_for(target)
        message = PoseWithCovarianceStamped()
        message.header.frame_id = arena.frame_id
        message.pose.pose.position.x = pose.x_m
        message.pose.pose.position.y = pose.y_m
        message.pose.pose.orientation.z = math.sin(pose.yaw_rad / 2.0)
        message.pose.pose.orientation.w = math.cos(pose.yaw_rad / 2.0)
        # Same default uncertainty as RViz's 2D Pose Estimate.
        message.pose.covariance[0] = 0.25
        message.pose.covariance[7] = 0.25
        message.pose.covariance[35] = math.radians(15.0) ** 2
        self._check_canceled()
        message.header.stamp = self.get_clock().now().to_msg()
        self._initial_pose_publisher.publish(message)
        self.get_logger().info(f'Pose inicial enviada: {target}.')

    def _clear_navigation_costmaps(self) -> None:
        """Try both costmaps before each mission; failures only produce logs."""
        timeout = self._server_timeout()
        for client in self._clear_costmap_clients:
            future = None
            try:
                deadline = time.monotonic() + timeout
                while True:
                    self._check_canceled()
                    remaining = deadline - time.monotonic()
                    if remaining <= 0.0:
                        raise TimeoutError('serviço indisponível')
                    if client.wait_for_service(timeout_sec=min(0.1, remaining)):
                        break
                self._check_canceled()
                future = client.call_async(ClearEntireCostmap.Request())
                if self._wait_future(future, timeout) is None:
                    raise RuntimeError('sem resposta')
                self.get_logger().info(f'Costmap limpo: {client.srv_name}.')
            except MissionCanceled:
                raise
            except Exception as error:
                self.get_logger().warning(
                    f'Falha ao limpar {client.srv_name}: {error}. '
                    'A missão seguirá normalmente.')
            finally:
                if future is not None and not future.done():
                    future.cancel()
        self._check_canceled()

    def _execute_callback(self, goal_handle: Any) -> ExecuteMission.Result:
        plan_id = str(goal_handle.request.plan_id)
        with self._lock:
            if getattr(goal_handle, 'is_cancel_requested', False):
                return self._result(goal_handle, ExecuteMission.Result.CANCELED, 0, '',
                                    f'Missão {plan_id!r} cancelada antes de iniciar.')
            if getattr(self, '_busy', False):
                message = (f'Missão {plan_id!r} recusada: já existe uma missão em andamento. '
                           'Aguarde a conclusão ou cancele a missão atual antes de enviar outra.')
                self.get_logger().error(message)
                return self._result(goal_handle, ExecuteMission.Result.BUSY, 0, '', message)
            self._busy = True
            self._status = 'starting'
            self._current_step_index = 0
            self._completed_steps = 0
            self._last_plan_id = plan_id
            goal_id = getattr(goal_handle, 'goal_id', None)
            self._last_goal_id = bytes(goal_id.uuid).hex() if goal_id else None
            self._mission_goal_handle = goal_handle
            self._cancel_event.clear()
        started_at = time.monotonic()
        try:
            self._publish_mission_active(True)
            arena, plan = self._load_goal_files(plan_id)
            self._check_canceled()
            start_pose = str(getattr(goal_handle.request, 'start_pose', ''))
            if start_pose:
                if not arena.has_target(start_pose):
                    choices = ', '.join(['start', 'finish', *sorted(arena.service_areas)])
                    raise ConfigurationError(
                        f'start_pose {start_pose!r} inválido; opções: {choices}.')
                plan = replace(plan, initial_location=start_pose)
                validate_plan(plan, arena, tuple(self._world_state.snapshot()[2]), self._check_canceled)
                wait_s = self._nonnegative_float_parameter('start_pose_wait_s')
            self._initialize_localization(arena, start_pose)
            if start_pose:
                if wait_s > 0.0:
                    self.get_logger().info(
                        f'Aguardando {wait_s:g} s para estabilizar a localização.')
                self._wait_for_localization(wait_s)
            self._clear_navigation_costmaps()
            result = self._execute_validated_mission(goal_handle, arena, plan)
            elapsed_s = time.monotonic() - started_at
            result.message += f' Tempo total de execução: {elapsed_s:.2f} s.'
            return result
        except (ConfigurationError, StepFailed, MissionCanceled) as error:
            code = (ExecuteMission.Result.CONFIGURATION_ERROR if isinstance(error, ConfigurationError)
                    else ExecuteMission.Result.CANCELED if isinstance(error, MissionCanceled)
                    else ExecuteMission.Result.STEP_FAILED)
            self._status = 'canceled' if isinstance(error, MissionCanceled) else 'failed'
            message = f'Missão {plan_id!r} não iniciada: {error}'
            self.get_logger().error(message)
            return self._result(goal_handle, code, 0, '', message)
        except Exception as error:
            self._status = 'failed'
            message = f'Falha interna ao iniciar missão {plan_id!r}: {error}'
            self.get_logger().error(message)
            return self._result(goal_handle, ExecuteMission.Result.INTERNAL_ERROR, 0, '', message)
        finally:
            with self._lock:
                self._mission_goal_handle = None
                self._busy = False
                if self._live_operation_tracker().reset():
                    self._publish_world_state()
                self._publish_navigation_target('')
                self._publish_mission_active(False)

    def _execute_validated_mission(self, goal_handle: Any, arena: Arena, plan: Plan) -> ExecuteMission.Result:
        self._stack_alignment = None
        self._last_stack_placement = None
        self._status = 'running'
        self._departure_completed_for = None
        self._last_departed_service_area = None
        self._service_area_vision_active = False
        self._current_location = 'start'
        self._current_wall_distance_mm = None
        self._current_lateral_position_mm = 0.0
        self._last_follow_wall_result = None
        self._last_lateral_travel_direction = 0
        self._tag_observations.clear()
        self._pp_reference_observations = {}
        self._last_pp_scene = None
        self._pp_aligned_reference = None
        self._pp_reference_views = {}
        self._pp_direct_pick_tag = None
        self._pp_skip_correct_pick_tag = None
        self._pp_organizing = False
        self._pp_final_state = {}
        self._pp_verified = set()
        self._pp_owned_slots = set()
        self._pp_selection_views = set()
        self._pp_expected_occupancy = {}
        self._pp_failed_tags = set()
        self._pp_abandoned_references = set()
        self._pp_inventory_pending = False
        self._inventory_recovery_pending = False
        self._unconfirmed_action_pending = False
        self._placed_tag_viewpoints.clear()
        self._container_observations.clear()
        self._safety_search_history = {}
        self._safety_search_attempts = {}
        self._search_phase = 0
        self._search_led_off = False
        self._container_search_positions.clear()
        self._visited_search_positions.clear()
        self._blocked_search_positions.clear()
        self._last_wall_control_protection_stop = False
        self._last_search_protection_limit = None
        self._last_table_observation = None
        self._scene_observations = {}
        self._direct_pick_observation = None
        completed = 0
        self._completed_steps = 0
        self._current_step_index = 0
        self._failed_step_id = ''
        self._delivery_outcomes = []
        self._last_delivery_action = None
        self._mission_failures = []
        self._task_attempts = {}
        self._flexible_pick = False
        self._active_world_operation = ''
        self._live_operation_tracker().reset()
        self._required_color_tags = set()
        with self._lock:
            self._active_children = {}
        try:
            with self._lock:
                self._arena = arena
                self._map_pose_history = deque(maxlen=600)
                self._map_history_odometry = None
            self._current_location = plan.initial_location
            # Every validated mission starts from an empty logical inventory,
            # regardless of the previous execution's outcome.
            self._world_state.reset()
            self._publish_world_state()
            if self._current_location in arena.service_areas:
                self._activate_service_area_vision()
            self._run_plan(goal_handle, plan)
            completed = self._completed_steps
            error = self._retry_operation(self._deactivate_service_area_vision, 'Desligar visão')
            if error is not None:
                self._record_mission_failure(Step('vision_cleanup', 'cleanup'), error)
            failures = getattr(self, '_mission_failures', [])
            if failures:
                self._status = 'completed_with_failures'
                return self._result(
                    goal_handle, ExecuteMission.Result.STEP_FAILED, completed, failures[0][0],
                    f"Plano '{plan.plan_id}' encerrado com {len(failures)} falha(s); "
                    'tarefas independentes foram executadas. ' + ' | '.join(msg for _, msg in failures))
            self._status = 'succeeded'
            return self._result(
                goal_handle,
                ExecuteMission.Result.SUCCESS,
                completed,
                '',
                f"Plano '{plan.plan_id}' concluído.",
            )
        except MissionCanceled as error:
            self._status = 'canceled'
            return self._result(
                goal_handle,
                ExecuteMission.Result.CANCELED,
                self._completed_steps,
                self._failed_step_id,
                str(error),
            )
        except ConfigurationError as error:
            self._status = 'failed'
            return self._result(
                goal_handle,
                ExecuteMission.Result.CONFIGURATION_ERROR,
                self._completed_steps,
                self._failed_step_id,
                str(error),
            )
        except StepFailed as error:
            self._status = 'failed'
            return self._result(
                goal_handle,
                ExecuteMission.Result.STEP_FAILED,
                self._completed_steps,
                self._failed_step_id,
                str(error),
            )
        except Exception as error:
            self.get_logger().error(f'Falha interna na missão: {error}')
            self._status = 'failed'
            return self._result(
                goal_handle,
                ExecuteMission.Result.INTERNAL_ERROR,
                self._completed_steps,
                self._failed_step_id,
                str(error),
            )
        finally:
            try:
                self._deactivate_service_area_vision()
            except Exception as error:
                self.get_logger().error(f'Falha ao desligar visão após missão: {error}')
            known, held, cargo = self._world_state.snapshot()
            self._inventory_recovery_pending = (
                not known or held != EMPTY or any(tag != EMPTY for tag in cargo.values()))
            self._cancel_event.clear()
            self._arena = None
            self._active_world_operation = ''
            self._live_operation_tracker().reset()
            try:
                self._publish_world_state()
            except Exception as error:
                self.get_logger().error(f'Falha ao publicar estado final: {error}')
            with self._lock:
                self._active_children = {}

    def destroy_node(self):
        self._cancel_event.set()
        self._cancel_active_child()
        self._server.destroy()
        return super().destroy_node()


def _spin_executor(executor, node) -> None:
    """Isolate callback exceptions so an operational failure does not exit ROS."""
    while rclpy.ok():
        try:
            executor.spin_once()
        except ExternalShutdownException:
            raise
        except Exception as error:
            if not rclpy.ok():
                break
            node.get_logger().error(f'Falha em callback ROS; executor continua ativo: {error}')
            threading.Event().wait(0.05)


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=4)
    exit_code = 0
    try:
        node = MissionManager()
        executor.add_node(node)
        _spin_executor(executor, node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as error:
        if node is not None:
            node.get_logger().fatal(f'Falha fatal no mission manager: {error}')
        else:
            print(f'Falha fatal no mission manager: {error}')
        exit_code = 1
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())
