"""Serialized ROS 2 action servers for all manipulation capabilities."""

from __future__ import annotations

import copy
from dataclasses import replace
import math
from pathlib import Path
import random
import threading
import time
from typing import Any, Callable

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, TwistStamped
from interfaces.action import (
    CorrectPrecisionPlacement,
    PickObject,
    PlaceAtPose,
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
    ContainerStampedDetection, ManipulationFeedback, ManipulationResult,
    SceneObservation, TableSurfaceGrid,
)
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.exceptions import InvalidHandle
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from so_arm_101_moveit_config.configuracao import (
    ACELERACAO_MAXIMA,
    ACELERACAO_MAXIMA_DA_GARRA,
    ESTADOS_DOS_GRUPOS,
    GRUPO_BRACO,
    GRUPO_BRACO_CONTAINER,
    GRUPO_GARRA,
    REFERENCIAL_BASE,
    TOLERANCIA_DA_JUNTA_DA_GARRA,
    TOLERANCIA_DAS_JUNTAS_DE_ESTADOS,
    VELOCIDADE_MAXIMA,
    VELOCIDADE_MAXIMA_DA_GARRA,
)
from so_arm_101_moveit_config.movimento import (
    ExecutorDoMoveIt,
    FalhaDoMoveIt,
    MovimentoIncerto,
    OperacaoCancelada,
)
from so_arm_101_moveit_config.restricoes import (
    criar_pose,
    normalizar_angulo_de_pegada,
    restricoes_de_deposito_em_container,
    restricoes_de_pegada,
    restricoes_de_pegada_frontal,
    restricoes_de_pre_pegada,
)

from .errors import (
    ConfigurationError,
    MotionFailed,
    FeatureUnavailable,
    NoFreeSpace,
    ObjectNotFound,
    ObjectOutOfReach,
    PerceptionUnavailable,
    PickRecoveryRequired,
    ServerUnavailable,
)
from .base_wiggle import run_base_wiggle_sequence
from .base_linear import run_base_linear
from .profiles import load_profiles, PickupProfile, PlacementProfile, ProfileSet
from .precision_correction import CorrectionConfig, plan_correction


_ERROR_CODES = {
    ConfigurationError: ManipulationResult.CONFIGURATION_ERROR,
    ObjectNotFound: ManipulationResult.OBJECT_NOT_FOUND,
    ServerUnavailable: ManipulationResult.SERVER_UNAVAILABLE,
    PerceptionUnavailable: ManipulationResult.PERCEPTION_UNAVAILABLE,
    NoFreeSpace: ManipulationResult.NO_FREE_SPACE,
    FeatureUnavailable: ManipulationResult.FEATURE_UNAVAILABLE,
}


def _interfaces_are_compatible() -> bool:
    """Check the generated ROS types required by this server at startup."""
    return all((
        hasattr(PickObject.Result(), 'observed_detections'),
        hasattr(PickObject.Result(), 'scene_observation'),
        hasattr(PickObject.Goal(), 'alignment_completed'),
        hasattr(PlaceOnPrecisionTable.Goal(), 'require_empty_slot'),
        hasattr(PickObject.Goal(), 'use_observed_detection'),
        hasattr(PickObject.Result(), 'used_observed_detection'),
        hasattr(PickObject.Result, 'RECOVERY_ALIGNMENT_REQUIRED'),
        hasattr(StackObject.Goal(), 'require_alignment'),
        hasattr(PickObject.Goal(), 'apriltag_max_depth_m'),
        hasattr(StackObject.Goal(), 'apriltag_max_depth_m'),
        hasattr(PlaceOnTable.Goal(), 'apriltag_max_depth_m'),
        hasattr(PlaceOnPrecisionTable.Goal(), 'apriltag_max_depth_m'),
        hasattr(StackObject.Result, 'RECOVERY_ALIGNMENT_REQUIRED'),
        hasattr(PrepareManipulator.Goal(), 'gripper_loaded'),
        hasattr(PrepareManipulator.Goal(), 'profile'),
        hasattr(SceneObservation, 'CONTAINERS_HSV'),
        hasattr(ContainerStampedDetection(), 'mask_area_px'),
    ))


class ManipulationServer(Node):
    """Owns the arm/gripper resource and exposes semantic manipulation actions."""

    def __init__(self) -> None:
        """Load calibrated profiles and create the serialized action servers."""
        super().__init__('manipulation_server')
        if not _interfaces_are_compatible():
            raise ConfigurationError(
                'As interfaces de manipulação instaladas estão desatualizadas; '
                'recompile interfaces antes de iniciar manipulation.'
            )
        share = Path(get_package_share_directory('manipulation'))
        defaults = {
            'profiles_file': str(share / 'config' / 'profiles.yaml'),
            'cargo_slots_file': str(share / 'config' / 'cargo_slots.yaml'),
            'move_group_action': '/move_action',
            'vision_action': '/vision/analyze_scene',
            'container_target_topic': '/manipulation/container_release_target',
            'joint_states_topic': '/joint_states',
            'floor_frame': 'base_footprint',
            'base_motion.cmd_vel_topic': '/cmd_vel',
            'base_motion.command_frame': 'base_footprint',
            'pick_action': 'manipulation/pick',
            'store_action': 'manipulation/store',
            'retrieve_action': 'manipulation/retrieve',
            'place_on_table_action': 'manipulation/place_on_table',
            'place_in_container_action': 'manipulation/place_in_container',
            'stack_action': 'manipulation/stack',
            'place_on_precision_table_action': 'manipulation/place_on_precision_table',
            'correct_precision_placement_action': 'manipulation/correct_precision_placement',
            'place_on_shelf_action': 'manipulation/place_on_shelf',
            'place_at_pose_action': 'manipulation/place_at_pose',
            'prepare_action': 'manipulation/prepare',
            'moveit_server_timeout_s': 15.0,
            'recovery_max_attempts': 2,
            'moveit_action_timeout_s': 120.0,
            'container_deposit_y_min_m': -0.30,
            'container_deposit_y_max_m': -0.10,
            'vision_analysis_duration_s': 2.0,
            'table_apriltag_clearance_radius_m': 0.02,
            'table_apriltag_blocking_enabled': True,
            'stack_use_previous_cube_tag': True,
            'vision_detectors.pick': ['apriltags', 'containers_hsv'],
            'vision_detectors.place_on_table': [
                'table_surface', 'apriltags', 'containers_hsv'],
            'vision_detectors.place_in_container': ['containers_hsv'],
            'vision_detectors.stack': ['apriltags', 'containers_hsv'],
            'vision_detectors.place_on_precision_table': ['apriltags'],
            'vision_detectors.correct_precision_placement': ['apriltags'],
        }
        defaults.update({
            f'precision_correction.{name}': value
            for name, value in vars(CorrectionConfig()).items()
        })
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self._correction_config()

        profiles_path = (
            str(self.get_parameter('profiles_file').value)
            or defaults['profiles_file']
        )
        cargo_path = (
            str(self.get_parameter('cargo_slots_file').value)
            or defaults['cargo_slots_file']
        )
        self._profiles = load_profiles(profiles_path, cargo_path)
        self._validate_named_states(self._profiles)
        self._vision_detector_masks = {
            operation: self._parse_detector_names(
                operation,
                list(self.get_parameter(
                    f'vision_detectors.{operation}').value),
            )
            for operation in (
                'pick', 'place_on_table', 'place_in_container', 'stack',
                'place_on_precision_table', 'correct_precision_placement'
            )
        }

        self._table_apriltag_blocking_enabled = bool(
            self.get_parameter('table_apriltag_blocking_enabled').value)
        self._table_apriltag_clearance_radius_m = float(
            self.get_parameter('table_apriltag_clearance_radius_m').value)
        if (not math.isfinite(self._table_apriltag_clearance_radius_m)
                or self._table_apriltag_clearance_radius_m < 0.0):
            raise ConfigurationError(
                'table_apriltag_clearance_radius_m deve ser finito e '
                'não negativo.')

        self._floor_frame = str(self.get_parameter('floor_frame').value)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._callback_group = ReentrantCallbackGroup()
        self._busy = False
        self._active_operation = ''
        self._effect_known = True
        self._effect_location = ManipulationResult.LOCATION_UNKNOWN
        self._lock = threading.RLock()
        self._base_motion_active = threading.Event()
        self._base_command_frame = str(self.get_parameter('base_motion.command_frame').value)
        self._base_velocity_publisher = self.create_publisher(
            TwistStamped, str(self.get_parameter('base_motion.cmd_vel_topic').value), 1)
        self._cancel_event = threading.Event()
        recovery_attempts = self.get_parameter('recovery_max_attempts').value
        if isinstance(recovery_attempts, bool) or not isinstance(recovery_attempts, int) or recovery_attempts < 1:
            raise ConfigurationError('recovery_max_attempts deve ser inteiro positivo.')
        self._container_y_bounds()  # Reject invalid configuration before accepting goals.
        self._motion = ExecutorDoMoveIt(
            self,
            cancelamento_solicitado=self._cancel_event.is_set,
            callback_group=self._callback_group,
            move_group_action=str(self.get_parameter('move_group_action').value),
            vision_action=str(self.get_parameter('vision_action').value),
            joint_states_topic=str(self.get_parameter('joint_states_topic').value),
            monitorar_estados_continuamente=False,
            max_attempts=recovery_attempts,
            action_timeout_s=float(self.get_parameter('moveit_action_timeout_s').value),
            recuperacao_por_reposicionamento=lambda: (
                self._active_operation == 'pick'
                and self._effect_location == ManipulationResult.LOCATION_SOURCE),
        )
        self.container_target_publisher = self.create_publisher(
            PoseStamped,
            str(self.get_parameter('container_target_topic').value),
            1,
        )

        common = {
            'goal_callback': self._goal_callback,
            'cancel_callback': self._cancel_callback,
            'callback_group': self._callback_group,
        }
        self._servers = [
            ActionServer(
                self, CorrectPrecisionPlacement,
                str(self.get_parameter('correct_precision_placement_action').value),
                execute_callback=self._guard_execute(
                    CorrectPrecisionPlacement, self._execute_correct_precision_placement), **common,
            ),
            ActionServer(
                self, PickObject, str(self.get_parameter('pick_action').value),
                execute_callback=self._guard_execute(PickObject, self._execute_pick), **common,
            ),
            ActionServer(
                self, StoreObject, str(self.get_parameter('store_action').value),
                execute_callback=self._guard_execute(StoreObject, self._execute_store), **common,
            ),
            ActionServer(
                self, RetrieveObject, str(self.get_parameter('retrieve_action').value),
                execute_callback=self._guard_execute(RetrieveObject, self._execute_retrieve), **common,
            ),
            ActionServer(
                self, PlaceOnTable,
                str(self.get_parameter('place_on_table_action').value),
                execute_callback=self._guard_execute(PlaceOnTable, self._execute_place_on_table), **common,
            ),
            ActionServer(
                self, PlaceInContainer,
                str(self.get_parameter('place_in_container_action').value),
                execute_callback=self._guard_execute(PlaceInContainer, self._execute_place_in_container), **common,
            ),
            ActionServer(
                self, StackObject, str(self.get_parameter('stack_action').value),
                execute_callback=self._guard_execute(StackObject, self._execute_stack), **common,
            ),
            ActionServer(
                self, PlaceOnPrecisionTable,
                str(self.get_parameter('place_on_precision_table_action').value),
                execute_callback=self._guard_execute(PlaceOnPrecisionTable, self._execute_place_on_precision_table), **common,
            ),
            ActionServer(
                self, PlaceOnShelf,
                str(self.get_parameter('place_on_shelf_action').value),
                execute_callback=self._guard_execute(PlaceOnShelf, self._execute_place_on_shelf), **common,
            ),
            ActionServer(
                self, PlaceAtPose,
                str(self.get_parameter('place_at_pose_action').value),
                execute_callback=self._guard_execute(PlaceAtPose, self._execute_place_at_pose), **common,
            ),
            ActionServer(
                self, PrepareManipulator, str(self.get_parameter('prepare_action').value),
                execute_callback=self._guard_execute(PrepareManipulator, self._execute_prepare), **common,
            ),
        ]
        self.get_logger().info(
            'Manipulação pronta; actions físicas independentes do estado da missão.'
        )

    @staticmethod
    def _validate_named_states(profiles: ProfileSet) -> None:
        arm_states = ESTADOS_DOS_GRUPOS.get(GRUPO_BRACO, {})
        gripper_states = ESTADOS_DOS_GRUPOS.get(GRUPO_GARRA, {})
        required_arm = {
            profiles.transport_empty_state,
            profiles.transport_loaded_state,
            *(profile.observation_state for profile in profiles.pickup.values()),
            *(slot.store_state for slot in profiles.cargo_slots.values()),
            *(slot.safe_state for slot in profiles.cargo_slots.values()),
            *(slot.retrieve_state for slot in profiles.cargo_slots.values()),
            *(
                profile.named_state
                for profile in profiles.placements.values()
                if profile.enabled and (profile.strategy == 'named_state'
                                        or profile.name == 'precision_table_front')
            ),
        }
        for profile in profiles.pickup.values():
            if profile.strategy == 'front':
                required_arm.update({'home', profile.pre_grasp_state})
        missing = sorted(state for state in required_arm if state not in arm_states)
        if missing:
            raise ConfigurationError(
                f'Estados do braço ausentes no SRDF: {missing}.'
            )
        required_gripper = {'open', 'pre_grip', 'grip'}
        missing_gripper = sorted(required_gripper - set(gripper_states))
        if missing_gripper:
            raise ConfigurationError(
                f'Estados da garra ausentes no SRDF: {missing_gripper}.'
            )

    def _goal_callback(self, _request: Any) -> GoalResponse:
        with self._lock:
            if self._busy:
                self.get_logger().warning(
                    'Goal de manipulação rejeitado: manipulador ocupado.'
                )
                return GoalResponse.REJECT
            self._busy = True
            self._active_operation = 'accepted'
            self._cancel_event.clear()
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle: Any) -> CancelResponse:
        self._cancel_event.set()
        if getattr(self, '_base_motion_active', None) is not None and self._base_motion_active.is_set():
            self._publish_base_velocity(0.0, 0.0, 0.0)
        self._motion.cancelar_objetivo_ativo()
        return CancelResponse.ACCEPT

    def _set_active(self, operation: str) -> None:
        with self._lock:
            self._active_operation = operation

    def _feedback(
        self,
        goal_handle: Any,
        action_type: Any,
        phase: int,
        progress: float,
        description: str,
    ) -> None:
        feedback = action_type.Feedback()
        feedback.status.phase = phase
        feedback.status.progress = float(progress)
        feedback.status.description = description
        try:
            goal_handle.publish_feedback(feedback)
        except Exception as error:
            self.get_logger().warning(f'Falha ao publicar feedback da manipulação: {error}')
        self.get_logger().info(description)

    def _arm_state(self, state: str, description: str) -> None:
        self._motion.mover_para_estado(
            GRUPO_BRACO,
            state,
            description,
            tolerancia=TOLERANCIA_DAS_JUNTAS_DE_ESTADOS,
            velocidade=VELOCIDADE_MAXIMA,
            aceleracao=ACELERACAO_MAXIMA,
        )

    def _observation_state(self, request: Any, profile_name: str = 'tabletop') -> str:
        """Resolve and validate an explicit per-area perception pose."""
        requested = str(getattr(request, 'observation_state', '')).strip()
        if requested and requested not in ESTADOS_DOS_GRUPOS.get(GRUPO_BRACO, {}):
            raise ConfigurationError(
                f"Estado de observação do braço desconhecido: '{requested}'."
            )
        return requested or self._profiles.pickup_profile(profile_name).observation_state

    def _shelf_ready_state(self, profile: PickupProfile, description: str) -> None:
        self._front_ready_state(profile.pre_grasp_state, profile.link4_to_link5_deg, description)

    def _front_ready_state(self, state: str, roll_deg: float, description: str) -> None:
        joints = dict(ESTADOS_DOS_GRUPOS[GRUPO_BRACO][state])
        joints['link4_to_link5'] = math.radians(roll_deg)
        self._motion.mover_para_posicoes_das_juntas(
            GRUPO_BRACO, joints, description,
            tolerancia=TOLERANCIA_DAS_JUNTAS_DE_ESTADOS,
            velocidade=VELOCIDADE_MAXIMA, aceleracao=ACELERACAO_MAXIMA,
        )

    def _gripper(self, state: str, description: str) -> None:
        self._motion.mover_para_estado(
            GRUPO_GARRA,
            state,
            description,
            tolerancia=TOLERANCIA_DA_JUNTA_DA_GARRA,
            velocidade=VELOCIDADE_MAXIMA_DA_GARRA,
            aceleracao=ACELERACAO_MAXIMA_DA_GARRA,
        )

    def _commit_gripper_transition(
        self, state: str, description: str, final_location: int,
    ) -> None:
        """Cross the load-transfer commit point without creating unknown state.

        Opening and closing are idempotent targets.  Once a semantic action
        reaches either target, a terminal/communication failure is handled
        optimistically: the requested transfer is recorded and the mission may
        recover the arm without replaying a possibly completed transfer.
        """
        try:
            self._gripper(state, description)
        except Exception as error:
            self._record_effect(final_location)
            self._optimistic_warning(
                f'{description} terminou sem confirmação; efeito físico '
                f'presumido no ponto de commit: {error}'
            )
            raise
        self._record_effect(final_location)

    def _optimistic_warning(self, message: str) -> None:
        """Log optimistic recovery without requiring a fully initialized test node."""
        try:
            self.get_logger().warning(message)
        except AttributeError:
            pass

    def _safe(self, gripper_loaded: bool) -> None:
        state = (
            self._profiles.transport_loaded_state
            if gripper_loaded
            else self._profiles.transport_empty_state
        )
        self._arm_state(state, 'Recolhendo o manipulador para transporte')

    def _transfer_state(self, description: str = 'Indo para a pose de observação'):
        profile = self._profiles.pickup_profile('tabletop')
        self._arm_state(profile.observation_state, description)

    def _ensure_moveit(self) -> None:
        timeout = float(self.get_parameter('moveit_server_timeout_s').value)
        if not math.isfinite(timeout) or timeout <= 0.0:
            raise ConfigurationError('moveit_server_timeout_s deve ser positivo.')
        attempts = int(self.get_parameter('recovery_max_attempts').value)
        for attempt in range(attempts):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                self._motion._verificar_cancelamento()
                if self._motion.cliente_do_move_group.wait_for_server(
                        timeout_sec=min(1.0, max(0.001, deadline - time.monotonic()))):
                    return
            self.get_logger().error(
                f'MoveIt indisponível: tentativa {attempt + 1}/{attempts}.')
        raise RuntimeError('Servidor MoveIt indisponível após tentativas limitadas.')

    @staticmethod
    def _parse_detector_names(operation: str, names: list[str]) -> int:
        bits = {
            'apriltags': SceneObservation.APRILTAGS,
            'containers_hsv': SceneObservation.CONTAINERS_HSV,
            'table_surface': SceneObservation.TABLE_SURFACE,
        }
        unknown = sorted({str(name) for name in names} - bits.keys())
        if unknown:
            raise ConfigurationError(
                f'vision_detectors.{operation} contém detectores desconhecidos: '
                f'{unknown}.'
            )
        mask = 0
        for name in names:
            mask |= bits[str(name)]
        required = {
            'pick': SceneObservation.APRILTAGS,
            'place_on_table': SceneObservation.TABLE_SURFACE,
            'place_in_container': SceneObservation.CONTAINERS_HSV,
            'stack': SceneObservation.APRILTAGS,
            'place_on_precision_table': SceneObservation.APRILTAGS,
            'correct_precision_placement': SceneObservation.APRILTAGS,
        }[operation]
        if mask & required != required:
            raise ConfigurationError(
                f'vision_detectors.{operation} deve incluir o detector '
                'necessário para a operação.'
            )
        return mask

    def _detector_mask(self, operation: str) -> int:
        configured = getattr(self, '_vision_detector_masks', None)
        if configured is not None:
            mask = int(configured[operation])
        else:
            defaults = {
                'pick': (
                    SceneObservation.APRILTAGS
                    | SceneObservation.CONTAINERS_HSV
                ),
                'place_on_table': (
                    SceneObservation.TABLE_SURFACE
                    | SceneObservation.APRILTAGS
                    | SceneObservation.CONTAINERS_HSV
                ),
                'place_in_container': SceneObservation.CONTAINERS_HSV,
                'place_on_precision_table': SceneObservation.APRILTAGS,
                'correct_precision_placement': SceneObservation.APRILTAGS,
                'stack': (
                    SceneObservation.APRILTAGS
                    | SceneObservation.CONTAINERS_HSV
                ),
            }
            mask = defaults[operation]
        return mask

    def _new_scene_observation(self, operation: str) -> SceneObservation:
        observation = SceneObservation()
        observation.requested_detectors = self._detector_mask(operation)
        return observation

    @staticmethod
    def _record_scene_observation(
        observation: SceneObservation,
        apriltags: list[Any],
        containers: list[Any],
    ) -> None:
        """Merge one successful camera session into the action observation."""
        observation.completed = True
        tags_by_id = {int(item.id): item for item in observation.apriltags}
        tags_by_id.update({int(item.id): item for item in apriltags})
        observation.apriltags = [copy.deepcopy(item) for item in tags_by_id.values()]
        observation.containers.extend(copy.deepcopy(containers))

    def _analyze_for_operation(
        self,
        operation: str,
        duration: float,
        observation: SceneObservation,
        *,
        work_surface_height_m: float,
        table_bounds: tuple[float, float, float, float, float] | None = None,
        apriltag_max_depth_m: float = 0.0,
    ) -> tuple[list[Any], list[Any], TableSurfaceGrid | None]:
        mask = int(observation.requested_detectors)
        table_requested = bool(mask & SceneObservation.TABLE_SURFACE)
        bounds = table_bounds or (0.0, 0.0, 0.0, 0.0, 0.0)
        result = self._motion.analisar_cena(
            duration,
            analisar_apriltags=bool(mask & SceneObservation.APRILTAGS),
            analisar_containers_hsv=bool(mask & SceneObservation.CONTAINERS_HSV),
            analisar_mesa_branca=table_requested,
            altura_mesa_m=float(work_surface_height_m),
            apriltag_max_depth_m=float(apriltag_max_depth_m),
            mesa_x_min_m=bounds[0],
            mesa_x_max_m=bounds[1],
            mesa_y_min_m=bounds[2],
            mesa_y_max_m=bounds[3],
            resolucao_grade_m=bounds[4],
        )
        if table_requested:
            apriltags, containers, table_grid = result
        else:
            apriltags, containers = result
            table_grid = None
        apriltags = list(apriltags)
        containers = list(containers)
        self._record_scene_observation(
            observation, apriltags, containers)
        return apriltags, containers, table_grid

    def _record_effect(self, location: int) -> None:
        """Record a completed physical load transition for the action result."""
        self._effect_location = int(location)

    def _mark_effect_unknown(self) -> None:
        """Report that an interrupted gripper transition has an ambiguous effect."""
        self._effect_known = False
        self._effect_location = ManipulationResult.LOCATION_LOST

    def _make_result(
        self,
        action_type: Any,
        goal_handle: Any,
        code: int,
        message: str,
        final_location: int | None = None,
        placed_pose: Any | None = None,
        failure: Exception | None = None,
        observed_detections: list[Any] | None = None,
        scene_observation: SceneObservation | None = None,
    ) -> Any:
        result = action_type.Result()
        result.outcome.code = int(code)
        result.outcome.effect_known = getattr(self, '_effect_known', True)
        result.outcome.final_object_location = int(
            final_location
            if final_location is not None
            else getattr(
                self, '_effect_location', ManipulationResult.LOCATION_UNKNOWN
            )
        )
        result.outcome.message = message
        if placed_pose is None and getattr(self, '_effect_known', False):
            placed_pose = getattr(self, '_effect_placed_pose', None)
        if placed_pose is not None and hasattr(result, 'placed_pose'):
            result.placed_pose = copy.deepcopy(placed_pose)
        if (
            action_type in (PickObject, StackObject, PlaceOnPrecisionTable)
            and isinstance(failure, PickRecoveryRequired)
        ):
            result.recovery_reason = failure.recovery_reason
            result.has_detected_pose = True
            result.detected_pose = copy.deepcopy(failure.detected_pose)
            if action_type is PickObject:
                result.moveit_error_code = failure.moveit_error_code
        if action_type is PickObject and observed_detections is not None:
            result.observed_detections = copy.deepcopy(observed_detections)
        if scene_observation is not None and hasattr(result, 'scene_observation'):
            result.scene_observation = copy.deepcopy(scene_observation)
        if code == ManipulationResult.SUCCESS:
            goal_handle.succeed()
        elif code == ManipulationResult.CANCELED:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return result

    def _guard_execute(self, action_type, callback):
        """Protect setup/result construction as well as the physical operation."""
        def execute(goal_handle):
            self._executing_guarded = True
            self._effect_known = True
            self._effect_placed_pose = None
            self._effect_location = (
                ManipulationResult.LOCATION_SOURCE if action_type is PickObject else
                ManipulationResult.LOCATION_CARGO if action_type is RetrieveObject else
                ManipulationResult.LOCATION_UNKNOWN if action_type in (
                    PrepareManipulator, CorrectPrecisionPlacement) else
                ManipulationResult.LOCATION_GRIPPER)
            try:
                return callback(goal_handle)
            except Exception as error:
                self.get_logger().error(f'Falha inesperada em callback de manipulação: {error}')
                result = action_type.Result()
                result.outcome.code = ManipulationResult.INTERNAL_ERROR
                result.outcome.message = str(error)
                result.outcome.effect_known = self._effect_known
                result.outcome.final_object_location = self._effect_location
                try:
                    if getattr(goal_handle, 'is_active', True):
                        goal_handle.abort()
                except Exception as terminal_error:
                    self.get_logger().error(f'Falha ao finalizar goal: {terminal_error}')
                return result
            finally:
                self._cancel_event.clear()
                with self._lock:
                    self._executing_guarded = False
                    self._busy = False
                    self._active_operation = ''
        return execute

    def _run(
        self,
        action_type: Any,
        goal_handle: Any,
        operation_name: str,
        operation: Callable[[], tuple[str, int] | tuple[str, int, Any]],
        *,
        requires_moveit: bool = True,
        observed_detections: list[Any] | None = None,
        scene_observation: SceneObservation | None = None,
    ) -> Any:
        self._set_active(operation_name)
        if operation_name != 'retrieve':
            self._prepared_cargo_retrieve = None
        self._effect_known = True
        self._effect_placed_pose = None
        self._effect_location = (
            ManipulationResult.LOCATION_SOURCE if operation_name == 'pick' else
            ManipulationResult.LOCATION_CARGO if operation_name == 'retrieve' else
            ManipulationResult.LOCATION_GRIPPER if operation_name == 'store'
            or operation_name.startswith('place') or operation_name == 'stack' else
            ManipulationResult.LOCATION_UNKNOWN)
        monitorando_estados = False
        try:
            if requires_moveit:
                self._ensure_moveit()
                self._motion.iniciar_monitoramento_dos_estados()
                monitorando_estados = True
                if not self._motion.aguardar_primeiro_estado():
                    self.get_logger().warning(
                        'Nenhum /joint_states novo recebido antes da operação.'
                    )
            outcome = operation()
            message, location = outcome[:2]
            placed_pose = outcome[2] if len(outcome) == 3 else None
            return self._make_result(
                action_type, goal_handle, ManipulationResult.SUCCESS,
                message, location, placed_pose,
                observed_detections=observed_detections,
                scene_observation=scene_observation,
            )
        except OperacaoCancelada as error:
            self._cancel_event.clear()
            return self._make_result(
                action_type, goal_handle, ManipulationResult.CANCELED,
                f'{error} O braço foi mantido na posição em que parou.',
                observed_detections=observed_detections,
                scene_observation=scene_observation,
            )
        except Exception as error:
            code = ManipulationResult.MOTION_FAILED
            for error_type, mapped_code in _ERROR_CODES.items():
                if isinstance(error, error_type):
                    code = mapped_code
                    break
            if (
                action_type is PickObject
                and 'não encontrada' in str(error).lower()
            ):
                code = ManipulationResult.OBJECT_NOT_FOUND
            self.get_logger().error(f'{operation_name} falhou: {error}')
            return self._make_result(
                action_type, goal_handle, code, str(error),
                failure=error, observed_detections=observed_detections,
                scene_observation=scene_observation,
            )
        finally:
            self._cancel_event.clear()
            try:
                if monitorando_estados:
                    self._motion.parar_monitoramento_dos_estados()
            except Exception as error:
                self.get_logger().error(f'Falha ao encerrar monitoramento: {error}')
            finally:
                with self._lock:
                    if not getattr(self, '_executing_guarded', False):
                        self._busy = False
                        self._active_operation = ''

    def _correction_config(self) -> CorrectionConfig:
        return CorrectionConfig(**{
            name: float(self.get_parameter(f'precision_correction.{name}').value)
            for name in CorrectionConfig.__dataclass_fields__
        })

    def _execute_correct_precision_placement(self, goal_handle: Any):
        action = CorrectPrecisionPlacement
        request = goal_handle.request
        observation = self._new_scene_observation('correct_precision_placement')
        plan = None
        push_executed = False

        def operation():
            nonlocal plan, push_executed
            config = self._correction_config()
            if request.tag_id < 0:
                raise ConfigurationError('tag_id não pode ser negativo.')
            if (not math.isfinite(request.apriltag_max_depth_m)
                    or request.apriltag_max_depth_m < 0.0):
                raise ConfigurationError('apriltag_max_depth_m deve ser finito e não negativo.')
            if request.use_observed_detection:
                detection = request.observed_detection
            else:
                self._arm_state(self._observation_state(request),
                                'Posicionando câmera para corrigir o cubo')
                self._feedback(goal_handle, action, ManipulationFeedback.OBSERVING,
                               0.1, f'Localizando cubo {request.tag_id} para correção')
                tags, _containers, _table = self._analyze_for_operation(
                    'correct_precision_placement',
                    float(self.get_parameter('vision_analysis_duration_s').value),
                    observation, work_surface_height_m=0.0,
                    apriltag_max_depth_m=request.apriltag_max_depth_m)
                detection = next((tag for tag in tags if tag.id == request.tag_id), None)
                if detection is None:
                    raise ObjectNotFound(f'AprilTag {request.tag_id} não encontrada.')
            if detection.id != request.tag_id:
                raise ConfigurationError('A detecção fornecida não corresponde à tag solicitada.')
            pose = PoseStamped()
            pose.header = detection.header
            pose.pose = detection.pose
            self._validate_target_pose(pose)
            plan = plan_correction(pose.pose, config)
            self._record_effect(ManipulationResult.LOCATION_DESTINATION)
            if not plan.poses:
                return (f'Cubo nivelado: {plan.tilt_deg:.2f}° '
                        f'(limiar {config.tilt_threshold_deg:.2f}°).',
                        ManipulationResult.LOCATION_DESTINATION)
            self._feedback(goal_handle, action, ManipulationFeedback.PREPARING,
                           0.2, f'Corrigindo inclinação de {plan.tilt_deg:.2f}°')
            self._gripper('closed', 'Fechando totalmente a garra para empurrar')
            steps = (
                (ManipulationFeedback.APPROACHING, 'Aproximando pelo lado elevado'),
                (ManipulationFeedback.APPROACHING, 'Empurrando cubo para o encaixe'),
                (ManipulationFeedback.RETREATING, 'Recuando à posição anterior ao empurrão'),
            )
            for index, (coordinates, (phase, description)) in enumerate(zip(plan.poses, steps)):
                self._feedback(goal_handle, action, phase, 0.35 + index*0.2, description)
                target = criar_pose(*coordinates)
                self._motion.executar_objetivo(
                    GRUPO_BRACO, restricoes_de_pegada(target),
                    config.velocity_scale, config.acceleration_scale)
                if index == 1:
                    push_executed = True
            self._feedback(goal_handle, action, ManipulationFeedback.RETREATING,
                           0.9, 'Retornando para detect_apriltags após o recuo')
            self._arm_state('detect_apriltags', 'Retornando para observação de AprilTags')
            return ('Empurrão executado; encaixe não verificado.',
                    ManipulationResult.LOCATION_DESTINATION)

        result = self._run(action, goal_handle, 'correct_precision_placement',
                           operation, scene_observation=observation)
        result.used_observed_detection = bool(request.use_observed_detection)
        result.push_executed = push_executed
        if plan is not None:
            result.tilt_deg = plan.tilt_deg
            (result.push_direction.x, result.push_direction.y,
             result.push_direction.z) = plan.direction
        return result

    def _execute_pick(self, goal_handle: Any) -> PickObject.Result:
        tag_id = int(goal_handle.request.tag_id)
        observed_detections: list[Any] = []
        scene_observation = self._new_scene_observation('pick')

        def remember(detections: list[Any]) -> None:
            by_id = {int(item.id): item for item in observed_detections}
            by_id.update({int(item.id): item for item in detections})
            observed_detections[:] = [
                by_id[item_id] for item_id in sorted(by_id)
            ]

        def operation() -> tuple[str, int, Any]:
            if tag_id < 0:
                raise ConfigurationError('tag_id não pode ser negativo.')
            profile = self._profiles.pickup_profile(goal_handle.request.profile)
            request = goal_handle.request
            if request.use_observed_detection:
                detection = request.observed_detection
                if detection.id != tag_id:
                    raise ConfigurationError('A detecção fornecida não corresponde à tag solicitada.')
                pose = PoseStamped()
                pose.header = detection.header
                pose.pose = detection.pose
                self._validate_target_pose(pose)
            last_error: Exception | None = None
            snapshot_tags: list[Any] | None = None
            for attempt in range(1, profile.attempts + 1):
                grasp_committed = False
                base_displaced = False
                detected_pose = None
                try:
                    self._feedback(
                        goal_handle, PickObject, ManipulationFeedback.PREPARING,
                        0.05, f'Preparando coleta {profile.name} ({attempt}/{profile.attempts})',
                    )
                    self._gripper('open', 'Abrindo a garra')
                    duration = float(self.get_parameter('vision_analysis_duration_s').value)
                    if request.use_observed_detection or snapshot_tags is not None:
                        # The manager owns scene lifetime and supplies the pose only
                        # at its recorded viewpoint. No arm/camera observation is needed.
                        self._feedback(goal_handle, PickObject, ManipulationFeedback.OBSERVING,
                                       0.20, f'Usando detecção memorizada da AprilTag {tag_id}')
                        x, y, tag_z, yaw = self._motion.pose_da_april_tag(
                            [request.observed_detection] if request.use_observed_detection else snapshot_tags,
                            tag_id, duration)
                    else:
                        observation = self._observation_state(request, profile.name)
                        self._arm_state(observation, 'Posicionando câmera sobre a mesa')
                        self._feedback(goal_handle, PickObject, ManipulationFeedback.OBSERVING,
                                       0.20, f'Localizando AprilTag {tag_id}')
                        attempt_detections: list[Any] = []
                        try:
                            tags, _containers, _table = self._analyze_for_operation(
                                'pick', duration, scene_observation,
                                work_surface_height_m=float(request.ws_height_cm) / 100.0,
                                apriltag_max_depth_m=request.apriltag_max_depth_m)
                            snapshot_tags = list(tags)
                            attempt_detections.extend(tags)
                            x, y, tag_z, yaw = self._motion.pose_da_april_tag(tags, tag_id, duration)
                        finally:
                            remember(attempt_detections)
                    detected_pose = criar_pose(x, y, tag_z, yaw)
                    request = goal_handle.request
                    if profile.strategy == 'front' and not request.alignment_completed:
                        raise PickRecoveryRequired(
                            'Preparando tentativa de alinhamento da base para a coleta frontal.',
                            detected_pose, PickObject.Result.RECOVERY_ALIGNMENT_REQUIRED)
                    if profile.reachability_filter_enabled:
                        reach_filter = self._pickup_reach_filter(profile)
                        if not reach_filter(x, y):
                            radius = math.hypot(
                                x - profile.reach_center_x_m,
                                y - profile.reach_center_y_m,
                            )
                            raise ObjectOutOfReach(
                                f'AprilTag {tag_id} detectada em x={x:.3f}, '
                                f'y={y:.3f} m (raio={radius:.3f} m), fora da '
                                'área de alcance configurada para a coleta.',
                                detected_pose,
                                PickObject.Result.RECOVERY_OUT_OF_REACH,
                            )
                    front = profile.strategy == 'front'
                    if front and not profile.pre_grasp_state:
                        raise ConfigurationError('Coleta frontal exige pre_grasp_state.')
                    self._feedback(
                        goal_handle, PickObject, ManipulationFeedback.APPROACHING,
                        0.40, 'Preparando coleta de frente na SH' if front
                        else 'Preparando aproximação do objeto sobre a mesa',
                    )
                    if front:
                        # A tag está no topo; o contato ocorre à meia altura.
                        grasp_pose = PoseStamped()
                        grasp_pose.header.frame_id = REFERENCIAL_BASE
                        grasp_pose.pose.orientation.w = 1.0
                        grasp_pose.pose.position.x = x
                        grasp_pose.pose.position.y = y + profile.grasp_y_offset_m
                        grasp_pose.pose.position.z = (
                            tag_z - profile.cube_size_m / 2.0 + profile.grasp_z_offset_m)
                        if profile.pre_grasp_base_retreat_m > 0.0:
                            base_displaced = True
                            self._move_shelf_base(goal_handle, -profile.pre_grasp_base_retreat_m,
                                                  max_speed_m_s=profile.base_linear_max_speed_m_s)
                        self._arm_state('home', 'Passando por home antes da pose de coleta da SH')
                        self._shelf_ready_state(profile, 'Preparando pose baixa para SH')
                        if profile.pre_grasp_base_retreat_m > 0.0:
                            self._move_shelf_base(goal_handle, profile.pre_grasp_base_retreat_m,
                                                  max_speed_m_s=profile.base_linear_max_speed_m_s)
                            base_displaced = False
                    else:
                        grasp_z = tag_z - profile.cube_size_m
                        grasp_yaw = (
                            normalizar_angulo_de_pegada(yaw) + profile.yaw_offset_deg)
                        grasp_pose = criar_pose(x, y, grasp_z, grasp_yaw)
                        approach_pose = criar_pose(
                            x, y, grasp_z + profile.approach_height_m, grasp_yaw)

                    if not front:
                        self._motion.executar_objetivo(
                            GRUPO_BRACO, restricoes_de_pre_pegada(approach_pose),
                            VELOCIDADE_MAXIMA, ACELERACAO_MAXIMA,
                        )
                    grasp_constraints = (
                        restricoes_de_pegada_frontal(
                            grasp_pose, profile.link3_to_link4_deg,
                            profile.joint_tolerance_deg, profile.link4_to_link5_deg,
                        )
                        if front else restricoes_de_pegada(grasp_pose)
                    )
                    self._motion.executar_objetivo(
                        GRUPO_BRACO, grasp_constraints,
                        VELOCIDADE_MAXIMA, ACELERACAO_MAXIMA,
                    )
                    self._feedback(
                        goal_handle, PickObject, ManipulationFeedback.GRASPING,
                        0.68, 'Fechando a garra no objeto',
                    )
                    grasp_committed = True
                    self._commit_gripper_transition(
                        'grip', 'Fechando a garra',
                        ManipulationResult.LOCATION_GRIPPER,
                    )
                    self._feedback(
                        goal_handle, PickObject, ManipulationFeedback.RETREATING,
                        0.82, 'Recolhendo o objeto da SH' if front
                        else 'Retirando o objeto da mesa',
                    )
                    if front:
                        self._shelf_ready_state(profile, 'Recolhendo para a pose de aproximação da SH')
                        if profile.post_grasp_base_retreat_m > 0.0:
                            self._move_shelf_base(goal_handle, -profile.post_grasp_base_retreat_m,
                                                  max_speed_m_s=profile.base_linear_max_speed_m_s)
                        self._arm_state('home', 'Finalizando coleta da SH em home')
                    else:
                        self._motion.executar_objetivo(
                            GRUPO_BRACO, restricoes_de_pre_pegada(approach_pose),
                            VELOCIDADE_MAXIMA, ACELERACAO_MAXIMA,
                        )
                        self._transfer_state(
                            'Retornando para a pose de observação após a coleta'
                        )
                    return (
                        f'Objeto {tag_id} coletado com perfil {profile.name}.',
                        ManipulationResult.LOCATION_GRIPPER,
                    )
                except OperacaoCancelada:
                    raise
                except PickRecoveryRequired:
                    raise
                except FalhaDoMoveIt as error:
                    if base_displaced:
                        raise MotionFailed(
                            'Coleta SH interrompida com a base recuada; é necessário novo alinhamento.'
                        ) from error
                    if (
                        not grasp_committed
                        and detected_pose is not None
                        and error.error_code == 99999
                    ):
                        if profile.strategy == 'front':
                            self._arm_state(
                                'home',
                                'Retornando para home antes de recuperar a coleta da SH',
                            )
                        raise PickRecoveryRequired(
                            f'{error} A base pode ser reposicionada usando a '
                            'pose detectada da AprilTag.',
                            detected_pose,
                            PickObject.Result.RECOVERY_MOVEIT_UNREACHABLE,
                            error.error_code,
                        ) from error
                    last_error = error
                    if grasp_committed:
                        raise
                    if attempt < profile.attempts:
                        self.get_logger().warning(
                            f'Tentativa de coleta {attempt} falhou: {error}'
                        )
                except Exception as error:
                    last_error = error
                    if grasp_committed or base_displaced:
                        raise
                    if attempt < profile.attempts:
                        self.get_logger().warning(
                            f'Tentativa de coleta {attempt} falhou: {error}'
                        )
            assert last_error is not None
            if 'não encontrada' in str(last_error).lower():
                raise ObjectNotFound(str(last_error)) from last_error
            raise last_error

        result = self._run(
            PickObject,
            goal_handle,
            'pick',
            operation,
            observed_detections=observed_detections,
            scene_observation=scene_observation,
        )
        if isinstance(result, PickObject.Result):
            result.used_observed_detection = bool(goal_handle.request.use_observed_detection)
        return result

    def _execute_store(self, goal_handle: Any) -> StoreObject.Result:
        slot_id = str(goal_handle.request.slot_id)

        def operation() -> tuple[str, int]:
            slot = self._profiles.cargo_slots.get(slot_id)
            if slot is None:
                raise ConfigurationError(f"Compartimento não configurado: '{slot_id}'.")
            self._transfer_state(
                'Garantindo a pose de observação antes do compartimento'
            )
            self._arm_state(slot.safe_state, 'Indo para a pose segura do compartimento')
            self._feedback(
                goal_handle, StoreObject, ManipulationFeedback.APPROACHING,
                0.30, f"Levando objeto ao compartimento '{slot_id}'",
            )
            self._arm_state(slot.store_state, 'Posicionando sobre o compartimento')
            self._feedback(
                goal_handle, StoreObject, ManipulationFeedback.RELEASING,
                0.65, 'Liberando objeto no compartimento',
            )
            self._commit_gripper_transition(
                'open', 'Abrindo a garra', ManipulationResult.LOCATION_CARGO)
            if goal_handle.request.prepare_retrieve:
                self._motion.mover_braco_e_garra_para_estados(
                    slot.safe_state, 'pre_grip',
                    'Preparando retirada imediata do objeto armazenado',
                )
                self._prepared_cargo_retrieve = slot_id
            else:
                self._arm_state(
                    slot.safe_state, 'Retornando à pose segura do compartimento'
                )
                self._transfer_state(
                    'Retornando do compartimento para a pose de observação'
                )
            return (
                f"Objeto armazenado em '{slot_id}'.",
                ManipulationResult.LOCATION_CARGO,
            )

        return self._run(StoreObject, goal_handle, 'store', operation)

    def _execute_retrieve(self, goal_handle: Any) -> RetrieveObject.Result:
        slot_id = str(goal_handle.request.slot_id)

        def operation() -> tuple[str, int]:
            slot = self._profiles.cargo_slots.get(slot_id)
            if slot is None:
                raise ConfigurationError(f"Compartimento não configurado: '{slot_id}'.")
            prepared = getattr(self, '_prepared_cargo_retrieve', None) == slot_id
            self._prepared_cargo_retrieve = None
            if not prepared:
                self._transfer_state(
                    'Garantindo a pose de observação antes da retirada do compartimento'
                )
            self._feedback(
                goal_handle, RetrieveObject, ManipulationFeedback.PREPARING,
                0.10, f"Indo para a pose segura de '{slot_id}' com a garra em pre_grip",
            )
            if not prepared:
                self._motion.mover_braco_e_garra_para_estados(
                    slot.safe_state, 'pre_grip',
                    'Preparando braço e garra juntos para a retirada',
                )
            self._feedback(
                goal_handle, RetrieveObject, ManipulationFeedback.APPROACHING,
                0.45, 'Descendo até o objeto armazenado',
            )
            self._arm_state(slot.retrieve_state, 'Indo para a pose de retirada')
            self._feedback(
                goal_handle, RetrieveObject, ManipulationFeedback.GRASPING,
                0.65, 'Fechando a garra no objeto armazenado',
            )
            self._commit_gripper_transition(
                'grip', 'Fechando a garra',
                ManipulationResult.LOCATION_GRIPPER,
            )
            try:
                self._feedback(
                    goal_handle, RetrieveObject, ManipulationFeedback.RETREATING,
                    0.80, 'Retornando à pose segura com o objeto',
                )
                self._arm_state(
                    slot.safe_state, 'Retornando à pose segura de retirada'
                )
            except Exception:
                # The retrieve committed when the gripper closed.  A retreat
                # failure changes the arm state, not the cube location.
                raise
            return (
                f"Objeto retirado de '{slot_id}'.",
                ManipulationResult.LOCATION_GRIPPER,
            )

        return self._run(RetrieveObject, goal_handle, 'retrieve', operation)

    @staticmethod
    def _validate_target_pose(pose) -> None:
        if pose.header.frame_id != REFERENCIAL_BASE:
            raise ConfigurationError(
                f"target_pose deve estar em '{REFERENCIAL_BASE}', não em "
                f"'{pose.header.frame_id}'."
            )
        values = (
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z,
            pose.pose.orientation.x, pose.pose.orientation.y,
            pose.pose.orientation.z, pose.pose.orientation.w,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ConfigurationError('target_pose contém valor não finito.')
        quaternion_norm = math.sqrt(sum(float(value) ** 2 for value in values[3:]))
        if quaternion_norm < 1e-6:
            raise ConfigurationError('target_pose possui quaternion nulo.')

    @staticmethod
    def _reach_filter(
        *,
        x_min: float | None,
        x_max: float | None,
        y_min: float | None,
        y_max: float | None,
        center_x: float,
        center_y: float,
        min_radius: float | None,
        max_radius: float | None,
        context: str,
    ) -> Callable[[float, float], bool]:
        if None in (x_min, x_max, y_min, y_max):
            raise FeatureUnavailable(
                f'Preencha os limites XY de alcance em {context}.'
            )
        if min_radius is None or max_radius is None:
            raise FeatureUnavailable(
                f'Preencha reach_min_radius_m e reach_max_radius_m em {context}.'
            )
        if x_min > x_max or y_min > y_max:
            raise ConfigurationError(
                f'Os limites XY de alcance em {context} são inválidos.'
            )
        if min_radius >= max_radius:
            raise ConfigurationError(
                'reach_min_radius_m deve ser menor que reach_max_radius_m em '
                f'{context}.'
            )

        def contains(x: float, y: float) -> bool:
            radius = math.hypot(x - center_x, y - center_y)
            return (
                x_min - 1e-9 <= x <= x_max + 1e-9
                and y_min - 1e-9 <= y <= y_max + 1e-9
                and radius + 1e-9 >= min_radius
                and radius <= max_radius + 1e-9
            )

        return contains

    @staticmethod
    def _pickup_reach_filter(
        profile: PickupProfile,
    ) -> Callable[[float, float], bool]:
        """Build the independent RL intersection CP/CL filter for pickup."""
        return ManipulationServer._reach_filter(
            x_min=profile.reach_x_min_m,
            x_max=profile.reach_x_max_m,
            y_min=profile.reach_y_min_m,
            y_max=profile.reach_y_max_m,
            center_x=profile.reach_center_x_m,
            center_y=profile.reach_center_y_m,
            min_radius=profile.reach_min_radius_m,
            max_radius=profile.reach_max_radius_m,
            context=f'pickup.{profile.name}',
        )

    @staticmethod
    def _table_reach_filter(
        profile: PlacementProfile,
    ) -> Callable[[float, float], bool]:
        """Return the common RL intersection CP/CL membership test."""
        bounds = (
            profile.search_x_min_m,
            profile.search_x_max_m,
            profile.search_y_min_m,
            profile.search_y_max_m,
        )
        if any(value is None for value in bounds):
            raise FeatureUnavailable(
                'Preencha search_x_min_m, search_x_max_m, search_y_min_m e '
                'search_y_max_m no perfil table antes de analisar AprilTags.'
            )
        if (
            profile.reach_min_radius_m is None
            or profile.reach_max_radius_m is None
        ):
            raise FeatureUnavailable(
                'Preencha reach_min_radius_m e reach_max_radius_m no perfil '
                'table antes de analisar AprilTags.'
            )
        if (
            profile.search_y_max_m is not None
            and profile.search_y_max_m > -0.10
        ):
            raise ConfigurationError(
                'search_y_max_m não pode ser maior que -0.10 m.'
            )
        return ManipulationServer._reach_filter(
            x_min=profile.search_x_min_m,
            x_max=profile.search_x_max_m,
            y_min=profile.search_y_min_m,
            y_max=profile.search_y_max_m,
            center_x=profile.reach_center_x_m,
            center_y=profile.reach_center_y_m,
            min_radius=profile.reach_min_radius_m,
            max_radius=profile.reach_max_radius_m,
            context='placements.table',
        )

    @staticmethod
    def _table_search_candidates(
        profile: PlacementProfile,
    ) -> list[tuple[float, float]]:
        """Build a bounded grid clipped to the arm reach annulus."""
        reach_filter = ManipulationServer._table_reach_filter(profile)
        bounds = (
            profile.search_x_min_m,
            profile.search_x_max_m,
            profile.search_y_min_m,
            profile.search_y_max_m,
        )
        x_min, x_max, y_min, y_max = (float(value) for value in bounds)
        step = float(profile.search_step_m)
        x_steps = math.floor((x_max - x_min) / step + 1e-9)
        y_steps = math.floor((y_max - y_min) / step + 1e-9)
        xs = [
            x_min + index * step
            for index in range(x_steps + 1)
        ]
        ys = [
            y_min + index * step
            for index in range(y_steps + 1)
        ]
        candidates = []
        for x in xs:
            for y in ys:
                if reach_filter(x, y):
                    candidates.append((x, y))
        if not candidates:
            raise ConfigurationError(
                'A interseção entre a região retangular de busca e a faixa '
                'de alcance do braço não contém candidatos.'
            )
        return candidates

    @staticmethod
    def _table_search_trials(
        profile: PlacementProfile,
        yaw_options_deg: tuple[float, ...],
    ) -> list[tuple[float, float, float, float]]:
        """Build candidate/yaw/padding trials in placement preference order."""
        if min(
            profile.free_space_half_extent_x_m,
            profile.free_space_half_extent_y_m,
        ) <= 0.0:
            raise ConfigurationError(
                'As meias dimensões da garra devem ser positivas.')
        preferred = float(profile.free_space_preferred_padding_m)
        minimum = float(profile.free_space_min_padding_m)
        if minimum < 0.0 or preferred < minimum:
            raise ConfigurationError(
                'As margens devem ser não negativas e a preferencial deve '
                'ser maior ou igual à mínima.')
        if not yaw_options_deg:
            raise ConfigurationError('Configure ao menos uma orientação da garra.')
        candidates = ManipulationServer._table_search_candidates(profile)
        random.shuffle(candidates)
        return [
            (x, y, float(yaw_deg), padding)
            for padding in dict.fromkeys((preferred, minimum))
            for x, y in candidates
            for yaw_deg in yaw_options_deg
        ]

    @staticmethod
    def _table_analysis_bounds(
        profile: PlacementProfile,
        yaw_options_deg: tuple[float, ...],
    ) -> tuple[float, float, float, float]:
        """Expand the center search region to observe every possible footprint."""
        x_min = float(profile.search_x_min_m)
        x_max = float(profile.search_x_max_m)
        y_min = float(profile.search_y_min_m)
        y_max = float(profile.search_y_max_m)
        half_x = float(profile.free_space_half_extent_x_m)
        half_y = float(profile.free_space_half_extent_y_m)
        padding = float(profile.free_space_preferred_padding_m)
        extents = []
        for yaw_deg in yaw_options_deg:
            yaw = math.radians(yaw_deg)
            cosine = abs(math.cos(yaw))
            sine = abs(math.sin(yaw))
            extents.append((
                (half_x + padding) * cosine + (half_y + padding) * sine,
                (half_x + padding) * sine + (half_y + padding) * cosine,
            ))
        extent_x = max(value[0] for value in extents)
        extent_y = max(value[1] for value in extents)
        return (
            x_min - extent_x,
            x_max + extent_x,
            y_min - extent_y,
            y_max + extent_y,
        )

    @staticmethod
    def _table_grid_footprint_is_free(
        grid: TableSurfaceGrid,
        x: float,
        y: float,
        yaw_deg: float,
        half_extent_x_m: float,
        half_extent_y_m: float,
        padding_m: float,
    ) -> bool:
        """Require every grid cell intersecting the oriented footprint to be free."""
        resolution = float(grid.resolution_m)
        width, height = int(grid.width), int(grid.height)
        if (
            resolution <= 0.0
            or width <= 0
            or height <= 0
            or len(grid.cells) != width * height
        ):
            raise PerceptionUnavailable('A grade da mesa possui geometria inválida.')
        yaw = math.radians(yaw_deg)
        cosine, sine = math.cos(yaw), math.sin(yaw)
        footprint_half = (
            float(half_extent_x_m) + float(padding_m),
            float(half_extent_y_m) + float(padding_m),
        )
        cell_half = resolution / 2.0
        extent_x = (
            footprint_half[0] * abs(cosine)
            + footprint_half[1] * abs(sine))
        extent_y = (
            footprint_half[0] * abs(sine)
            + footprint_half[1] * abs(cosine))
        covered_x_min = float(grid.x_min_m) - cell_half
        covered_x_max = (
            float(grid.x_min_m) + (width - 1) * resolution + cell_half)
        covered_y_min = float(grid.y_min_m) - cell_half
        covered_y_max = (
            float(grid.y_min_m) + (height - 1) * resolution + cell_half)
        if (
            x - extent_x < covered_x_min - 1e-9
            or x + extent_x > covered_x_max + 1e-9
            or y - extent_y < covered_y_min - 1e-9
            or y + extent_y > covered_y_max + 1e-9
        ):
            return False

        column_min = max(0, math.floor(
            (x - extent_x - cell_half - grid.x_min_m) / resolution))
        column_max = min(width - 1, math.ceil(
            (x + extent_x + cell_half - grid.x_min_m) / resolution))
        row_min = max(0, math.floor(
            (y - extent_y - cell_half - grid.y_min_m) / resolution))
        row_max = min(height - 1, math.ceil(
            (y + extent_y + cell_half - grid.y_min_m) / resolution))

        footprint_axes = ((cosine, sine), (-sine, cosine))
        cell_axes = ((1.0, 0.0), (0.0, 1.0))

        def intersects(cell_x: float, cell_y: float) -> bool:
            delta = (cell_x - x, cell_y - y)
            for axis in footprint_axes + cell_axes:
                center_distance = abs(
                    delta[0] * axis[0] + delta[1] * axis[1])
                footprint_projection = sum(
                    footprint_half[index] * abs(
                        basis[0] * axis[0] + basis[1] * axis[1])
                    for index, basis in enumerate(footprint_axes)
                )
                cell_projection = cell_half * (
                    abs(axis[0]) + abs(axis[1]))
                if center_distance > (
                    footprint_projection + cell_projection + 1e-9
                ):
                    return False
            return True

        checked = 0
        for row in range(row_min, row_max + 1):
            cell_y = float(grid.y_min_m) + row * resolution
            for column in range(column_min, column_max + 1):
                cell_x = float(grid.x_min_m) + column * resolution
                if not intersects(cell_x, cell_y):
                    continue
                checked += 1
                if grid.cells[row * width + column] != TableSurfaceGrid.FREE:
                    return False
        return checked > 0

    @staticmethod
    def _table_footprint_avoids_apriltags(
        tags: list[Any], x: float, y: float, yaw_deg: float,
        half_extent_x_m: float, half_extent_y_m: float, padding_m: float,
        radius_m: float, frame_id: str,
    ) -> bool:
        """Keep the gripper footprint outside each tag's metric exclusion disk."""
        yaw = math.radians(yaw_deg)
        cosine, sine = math.cos(yaw), math.sin(yaw)
        half_x = half_extent_x_m + padding_m
        half_y = half_extent_y_m + padding_m
        for tag in tags:
            if tag.header.frame_id != frame_id:
                raise PerceptionUnavailable(
                    'AprilTag e grade da mesa estão em referenciais diferentes.')
            dx = float(tag.pose.position.x) - x
            dy = float(tag.pose.position.y) - y
            if not (math.isfinite(dx) and math.isfinite(dy)):
                raise PerceptionUnavailable('AprilTag possui posição inválida.')
            local_x = dx * cosine + dy * sine
            local_y = -dx * sine + dy * cosine
            nearest_x = max(abs(local_x) - half_x, 0.0)
            nearest_y = max(abs(local_y) - half_y, 0.0)
            distance_squared = nearest_x * nearest_x + nearest_y * nearest_y
            if distance_squared <= radius_m ** 2 + 1e-12:
                return False
        return True

    @staticmethod
    def _select_free_table_position(
        candidates: list[tuple[float, float]],
        obstacles: list[tuple[float, ...]],
        half_extent_x_m: float,
        half_extent_y_m: float,
        preferred_padding_m: float,
        yaw_options_deg: tuple[float, ...],
        minimum_padding_m: float = 0.0,
    ) -> tuple[float, float, float]:
        """Shuffle positions and choose the first collision-free TCP pose."""
        if min(half_extent_x_m, half_extent_y_m) <= 0.0:
            raise ConfigurationError(
                'As meias dimensões da garra devem ser positivas.'
            )
        if preferred_padding_m < 0.0:
            raise ConfigurationError(
                'A margem preferencial deve ser maior ou igual a zero.'
            )
        if minimum_padding_m < 0.0:
            raise ConfigurationError(
                'A margem mínima deve ser maior ou igual a zero.'
            )
        if preferred_padding_m < minimum_padding_m:
            raise ConfigurationError(
                'A margem preferencial deve ser maior ou igual à margem '
                'mínima.'
            )
        if not yaw_options_deg:
            raise ConfigurationError('Configure ao menos uma orientação da garra.')

        def rectangles_overlap(
            center_a: tuple[float, float], half_a: tuple[float, float], yaw_a: float,
            center_b: tuple[float, float], half_b: tuple[float, float], yaw_b: float,
        ) -> bool:
            axes_a = (
                (math.cos(yaw_a), math.sin(yaw_a)),
                (-math.sin(yaw_a), math.cos(yaw_a)),
            )
            axes_b = (
                (math.cos(yaw_b), math.sin(yaw_b)),
                (-math.sin(yaw_b), math.cos(yaw_b)),
            )
            delta = (center_b[0] - center_a[0], center_b[1] - center_a[1])
            for axis in axes_a + axes_b:
                center_distance = abs(delta[0] * axis[0] + delta[1] * axis[1])
                projection_a = sum(
                    half_a[index] * abs(basis[0] * axis[0] + basis[1] * axis[1])
                    for index, basis in enumerate(axes_a)
                )
                projection_b = sum(
                    half_b[index] * abs(basis[0] * axis[0] + basis[1] * axis[1])
                    for index, basis in enumerate(axes_b)
                )
                if center_distance + 1e-9 >= projection_a + projection_b:
                    return False
            return True

        def collides(
            x: float, y: float, gripper_yaw: float, padding: float,
            obstacle: tuple[float, ...],
        ) -> bool:
            gripper_half = (
                half_extent_x_m + padding,
                half_extent_y_m + padding,
            )
            if len(obstacle) == 2:
                return rectangles_overlap(
                    (x, y), gripper_half, gripper_yaw,
                    (obstacle[0], obstacle[1]), (0.0, 0.0), 0.0,
                )
            if len(obstacle) == 3:
                dx = obstacle[0] - x
                dy = obstacle[1] - y
                local_x = (
                    dx * math.cos(gripper_yaw) + dy * math.sin(gripper_yaw)
                )
                local_y = (
                    -dx * math.sin(gripper_yaw) + dy * math.cos(gripper_yaw)
                )
                distance = math.hypot(
                    max(abs(local_x) - gripper_half[0], 0.0),
                    max(abs(local_y) - gripper_half[1], 0.0),
                )
                return distance + 1e-9 < obstacle[2]
            # (center_x, center_y, depth, width, yaw, uncertainty).
            center_x, center_y, depth, width, obstacle_yaw, uncertainty = obstacle
            return rectangles_overlap(
                (x, y), gripper_half, gripper_yaw,
                (center_x, center_y),
                (depth / 2.0 + uncertainty, width / 2.0 + uncertainty),
                obstacle_yaw,
            )

        shuffled_candidates = list(candidates)
        random.shuffle(shuffled_candidates)
        paddings = (preferred_padding_m, minimum_padding_m)
        for padding in dict.fromkeys(paddings):
            for candidate_x, candidate_y in shuffled_candidates:
                for yaw_deg in yaw_options_deg:
                    yaw = math.radians(yaw_deg)
                    if all(
                        not collides(
                            candidate_x, candidate_y, yaw, padding, obstacle,
                        )
                        for obstacle in obstacles
                    ):
                        return candidate_x, candidate_y, yaw_deg
        raise NoFreeSpace(
            'Nenhuma pose da região de busca comporta a área da garra '
            f'({2.0 * half_extent_x_m:.3f} x '
            f'{2.0 * half_extent_y_m:.3f} m) com margem mínima de '
            f'{minimum_padding_m:.3f} m sem atingir os obstáculos; '
            f'foram testados {len(candidates)} ponto(s) em '
            f'{len(yaw_options_deg)} orientação(ões).'
        )

    def _placement_profile(self, name: str, capability: str) -> PlacementProfile:
        profile = self._profiles.placements.get(name)
        if profile is None:
            raise ConfigurationError(f"Perfil de depósito ausente: '{name}'.")
        if not profile.enabled:
            raise FeatureUnavailable(
                f'{capability} ainda não está habilitado/calibrado.'
            )
        return profile

    def _publish_base_velocity(self, vx: float, vy: float, wz: float) -> None:
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self._base_command_frame
        message.twist.linear.x = float(vx)
        message.twist.linear.y = float(vy)
        message.twist.angular.z = float(wz)
        self._base_velocity_publisher.publish(message)

    def _shelf_base_pose(self):
        try:
            transform = self._tf_buffer.lookup_transform(
                'odom', self._base_command_frame, Time(),
                timeout=Duration(seconds=0.2))
        except TransformException as error:
            raise MotionFailed('Odometria indisponível para movimentação reta da SH.') from error
        age = (self.get_clock().now() - Time.from_msg(transform.header.stamp)).nanoseconds / 1e9
        t, q = transform.transform.translation, transform.transform.rotation
        if not all(math.isfinite(v) for v in (age, t.x, t.y, q.x, q.y, q.z, q.w)) or not -0.1 <= age <= 0.5:
            raise MotionFailed('Odometria inválida ou desatualizada para movimentação da SH.')
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.x, t.y, yaw

    def _move_shelf_base(self, goal_handle, distance_m, *, max_speed_m_s):
        def check_active():
            if self._cancel_event.is_set() or goal_handle.is_cancel_requested or not rclpy.ok():
                raise OperacaoCancelada('Movimentação reta da SH cancelada; base parada.')

        self.get_logger().info(f'Movimento reto SH: {distance_m:+.3f} m')
        self._base_motion_active.set()
        try:
            run_base_linear(
                distance_m, max_speed_m_s=max_speed_m_s,
                pose=self._shelf_base_pose, publish=self._publish_base_velocity,
                clock=time.monotonic, wait=self._cancel_event.wait, check_active=check_active)
        finally:
            self._base_motion_active.clear()

    def _wiggle_before_precision_release(self, goal_handle, action_type, profile) -> None:
        def check_active():
            if self._cancel_event.is_set() or goal_handle.is_cancel_requested or not rclpy.ok():
                raise OperacaoCancelada('Rebolada PP cancelada; base parada e garra mantida fechada.')

        check_active()
        def on_stage(index, total, stage):
            self._feedback(
                goal_handle, action_type, ManipulationFeedback.APPROACHING,
                0.65, f'Rebolada {index}/{total}: raio {stage.radius_m:.3f} m, '
                f'{stage.cycles} ciclos antes da soltura',
            )

        self._base_motion_active.set()
        try:
            run_base_wiggle_sequence(
                profile.base_wiggle, publish=self._publish_base_velocity,
                clock=time.monotonic, wait=self._cancel_event.wait, check_active=check_active,
                on_stage=on_stage,
            )
        finally:
            self._base_motion_active.clear()

    def _release_at_pose(
        self,
        goal_handle: Any,
        action_type: Any,
        release_pose: Any,
        profile: PlacementProfile,
        destination: str,
    ) -> tuple[str, int, Any]:
        """Approach, release, retreat and return to observation."""
        release_options = {}
        if profile.tilt_tolerance_deg is not None:
            release_options['tolerancia_de_inclinacao'] = math.radians(
                profile.tilt_tolerance_deg
            )
        self._feedback(
            goal_handle, action_type, ManipulationFeedback.APPROACHING,
            0.40, f'Aproximando do destino: {destination}',
        )
        if profile.approach_height_m > 0.0:
            approach_pose = copy.deepcopy(release_pose)
            approach_pose.pose.position.z += profile.approach_height_m
            self._motion.executar_objetivo(
                GRUPO_BRACO, (
                    restricoes_de_pegada(approach_pose, **release_options)
                    if profile.name == 'precision_table'
                    else restricoes_de_pre_pegada(approach_pose)
                ),
                VELOCIDADE_MAXIMA, ACELERACAO_MAXIMA,
            )
        self._motion.executar_objetivo(
            GRUPO_BRACO, restricoes_de_pegada(release_pose, **release_options),
            VELOCIDADE_MAXIMA, ACELERACAO_MAXIMA,
        )
        if action_type is PlaceOnPrecisionTable and profile.base_wiggle.enabled:
            self._wiggle_before_precision_release(goal_handle, action_type, profile)
        self._open_for_placement(goal_handle, action_type, destination)
        # Keep the confirmed release pose even if retreat/return fails later.
        self._effect_placed_pose = copy.deepcopy(release_pose)
        if profile.retreat_height_m > 0.0:
            retreat_pose = copy.deepcopy(release_pose)
            retreat_pose.pose.position.z += profile.retreat_height_m
            self._feedback(
                goal_handle, action_type, ManipulationFeedback.RETREATING,
                0.86, 'Elevando o braço após o depósito',
            )
            self._motion.executar_objetivo(
                GRUPO_BRACO, restricoes_de_pre_pegada(retreat_pose),
                VELOCIDADE_MAXIMA, ACELERACAO_MAXIMA,
            )
        self._return_after_placement()
        return (
            f'Objeto depositado: {destination}.',
            ManipulationResult.LOCATION_DESTINATION,
            release_pose,
        )

    def _release_front_at_pose(
        self, goal_handle: Any, action_type: Any, release_pose: Any,
        profile: PlacementProfile, destination: str,
    ) -> tuple[str, int, Any]:
        """Release from the front, then resume the standard placement flow."""
        self._feedback(
            goal_handle, action_type, ManipulationFeedback.APPROACHING,
            0.40, f'Preparando depósito frontal: {destination}',
        )
        self._arm_state('home', 'Passando por home antes do depósito frontal na PP')
        self._front_ready_state(profile.named_state, profile.link4_to_link5_deg,
                                'Preparando pose baixa para depósito na PP')
        self._motion.executar_objetivo(
            GRUPO_BRACO, restricoes_de_pegada_frontal(
                release_pose, profile.link3_to_link4_deg,
                profile.joint_tolerance_deg, profile.link4_to_link5_deg,
            ),
            VELOCIDADE_MAXIMA, ACELERACAO_MAXIMA,
        )
        if profile.base_wiggle.enabled:
            self._wiggle_before_precision_release(goal_handle, action_type, profile)
        self._open_for_placement(goal_handle, action_type, destination)
        self._effect_placed_pose = copy.deepcopy(release_pose)
        self._feedback(
            goal_handle, action_type, ManipulationFeedback.RETREATING,
            0.86, 'Recolhendo o braço após o depósito frontal na PP',
        )
        self._front_ready_state(profile.named_state, profile.link4_to_link5_deg,
                                'Recolhendo o braço após o depósito frontal')
        self._return_after_placement()
        return (f'Objeto depositado: {destination}.',
                ManipulationResult.LOCATION_DESTINATION, release_pose)

    def _open_for_placement(
        self, goal_handle: Any, action_type: Any, destination: str,
    ) -> None:
        self._feedback(
            goal_handle, action_type, ManipulationFeedback.RELEASING,
            0.72, f'Liberando objeto: {destination}',
        )
        self._commit_gripper_transition(
            'open', 'Abrindo a garra no destino',
            ManipulationResult.LOCATION_DESTINATION,
        )

    def _return_after_placement(self) -> None:
        self._transfer_state('Preparando a pose de observação após o depósito')

    def _release_in_container(
        self, goal_handle: Any, release_pose: PoseStamped,
        destination: str, link3_to_link4_max_deg: float = -10.0,
    ) -> tuple[str, int, PoseStamped]:
        """Move straight to the target position, release and return."""
        self._feedback(
            goal_handle, PlaceInContainer, ManipulationFeedback.APPROACHING,
            0.40, f'Movendo diretamente ao destino: {destination}',
        )
        # Publish the exact gripper_tcp_near target used below. The vision node
        # projects this pose over its cached observation frame for diagnosis.
        self.container_target_publisher.publish(release_pose)
        self._motion.executar_objetivo(
            GRUPO_BRACO_CONTAINER,
            restricoes_de_deposito_em_container(
                release_pose, link3_to_link4_max_deg),
            VELOCIDADE_MAXIMA, ACELERACAO_MAXIMA,
        )
        self._open_for_placement(goal_handle, PlaceInContainer, destination)
        self._return_after_placement()
        return (
            f'Objeto depositado: {destination}.',
            ManipulationResult.LOCATION_DESTINATION,
            release_pose,
        )

    def _container_y_bounds(self) -> tuple[float, float]:
        y_min = float(self.get_parameter('container_deposit_y_min_m').value)
        y_max = float(self.get_parameter('container_deposit_y_max_m').value)
        if not math.isfinite(y_min) or not math.isfinite(y_max) or y_min >= y_max:
            raise ConfigurationError('Faixa Y do contêiner deve ser finita, com mínimo < máximo.')
        return y_min, y_max

    @staticmethod
    def _container_release_pose(
        detection: Any, offset_xyz: tuple[float, float, float],
    ) -> PoseStamped:
        position = detection.pose.position
        coordinates = (float(position.x), float(position.y), float(position.z))
        if not all(math.isfinite(value) for value in coordinates):
            raise PerceptionUnavailable('Contêiner possui posição inválida.')
        dx, dy, dz = offset_xyz
        pose = PoseStamped()
        pose.header.frame_id = REFERENCIAL_BASE
        pose.pose.position.x = coordinates[0] + dx
        pose.pose.position.y = coordinates[1] + dy
        pose.pose.position.z = coordinates[2] + dz
        pose.pose.orientation.w = 1.0
        return pose

    @staticmethod
    def _table_profile_with_wall_limits(
        profile: PlacementProfile, request: Any,
    ) -> PlacementProfile:
        """Intersect the configured search with known lateral wall limits.

        The current mount maps base +Y (left) to arm +X, with no lateral
        translation. The margin includes the held object/gripper extent.
        """
        margin = profile.lateral_wall_margin_m
        if margin == 0.0:
            return profile
        bounds = {}
        for side, field, sign in (
            ('left', 'search_x_max_m', 1.0),
            ('right', 'search_x_min_m', -1.0),
        ):
            distance = float(getattr(request, f'{side}_wall_distance_m', 0.0))
            if not math.isfinite(distance) or distance < 0.0:
                raise ConfigurationError(f'Distância lateral {side} inválida.')
            if distance == 0.0:
                continue
            configured = getattr(profile, field)
            if configured is None:
                raise ConfigurationError(f'Configure {field} no perfil table.')
            limit = sign * (distance - margin)
            bounds[field] = (
                min(configured, limit) if sign > 0 else max(configured, limit))
        restricted = replace(profile, **bounds)
        if (restricted.search_x_min_m is not None
                and restricted.search_x_max_m is not None
                and restricted.search_x_min_m > restricted.search_x_max_m):
            raise NoFreeSpace('As margens das paredes laterais eliminam a região de busca.')
        return restricted

    def _execute_place_on_table(self, goal_handle: Any) -> PlaceOnTable.Result:
        scene_observation = self._new_scene_observation('place_on_table')
        block_apriltags = bool(
            self._table_apriltag_blocking_enabled
            and scene_observation.requested_detectors & SceneObservation.APRILTAGS)

        def operation() -> tuple[str, int, Any]:
            height_cm = float(goal_handle.request.ws_height_cm)
            profile = self._placement_profile('table', 'Depósito na mesa')
            profile = self._table_profile_with_wall_limits(profile, goal_handle.request)
            calibration = (
                profile.tcp_release_offset_cm,
                profile.free_space_preferred_yaw_deg,
                profile.free_space_alternate_yaw_deg,
            )
            if any(value is None for value in calibration):
                raise FeatureUnavailable(
                    'Preencha tcp_release_offset_cm, '
                    'free_space_preferred_yaw_deg e '
                    'free_space_alternate_yaw_deg no perfil table antes do '
                    'depósito na mesa.'
                )
            tcp_offset_cm, preferred_yaw_deg, alternate_yaw_deg = calibration
            yaw_options = (
                float(preferred_yaw_deg),
                float(alternate_yaw_deg),
            )
            if bool(goal_handle.request.use_fallback_pose):
                if profile.lateral_wall_margin_m > 0.0 and (
                    (profile.search_x_min_m is not None and profile.search_x_min_m > 0.0)
                    or (profile.search_x_max_m is not None and profile.search_x_max_m < 0.0)
                ):
                    raise NoFreeSpace('A posição de fallback viola a margem de parede lateral.')
                release_pose = criar_pose(
                    0.0,
                    -0.20,
                    (height_cm + float(tcp_offset_cm)) / 100.0,
                    float(preferred_yaw_deg),
                )
                self._feedback(
                    goal_handle, PlaceOnTable,
                    ManipulationFeedback.OBSERVING, 0.30,
                    'Usando posição padrão de fallback: '
                    f'x=0.000, y=-0.200 m; '
                    f'yaw={float(preferred_yaw_deg):.1f}°',
                )
                return self._release_at_pose(
                    goal_handle, PlaceOnTable, release_pose, profile,
                    f'mesa com altura de {height_cm:g} cm (fallback)',
                )
            trials = self._table_search_trials(profile, yaw_options)
            analysis_bounds = self._table_analysis_bounds(
                profile, yaw_options)
            observation = self._observation_state(goal_handle.request)
            self._feedback(
                goal_handle, PlaceOnTable, ManipulationFeedback.OBSERVING,
                0.10, 'Preparando a câmera para analisar a cena da mesa',
            )
            self._arm_state(
                observation, 'Preparando câmera para depósito na mesa')
            duration = float(
                self.get_parameter('vision_analysis_duration_s').value)
            try:
                tags, _containers, table_grid = self._analyze_for_operation(
                    'place_on_table', duration, scene_observation,
                    work_surface_height_m=height_cm / 100.0,
                    table_bounds=(
                        analysis_bounds[0], analysis_bounds[1],
                        analysis_bounds[2], analysis_bounds[3],
                        float(profile.search_step_m),
                    ),
                    apriltag_max_depth_m=(
                        goal_handle.request.apriltag_max_depth_m),
                )
            except OperacaoCancelada:
                raise
            except RuntimeError as error:
                raise PerceptionUnavailable(str(error)) from error
            if not isinstance(table_grid, TableSurfaceGrid):
                raise PerceptionUnavailable(
                    'A visão não retornou uma grade válida da mesa.')
            selected = next((
                trial
                for trial in trials
                if self._table_grid_footprint_is_free(
                    table_grid,
                    trial[0],
                    trial[1],
                    trial[2],
                    float(profile.free_space_half_extent_x_m),
                    float(profile.free_space_half_extent_y_m),
                    trial[3],
                )
                and (
                    not block_apriltags
                    or self._table_footprint_avoids_apriltags(
                        tags, trial[0], trial[1], trial[2],
                        float(profile.free_space_half_extent_x_m),
                        float(profile.free_space_half_extent_y_m),
                        trial[3],
                        self._table_apriltag_clearance_radius_m,
                        table_grid.header.frame_id,
                    )
                )
            ), None)
            if selected is None:
                raise NoFreeSpace(
                    'Nenhuma pose da região de busca teve toda a área da '
                    'garra confirmada como superfície livre'
                    + (' de AprilTags.' if block_apriltags else '.'))
            selected_x_m, selected_y_m, selected_yaw_deg, selected_padding_m = (
                selected)
            self._feedback(
                goal_handle, PlaceOnTable, ManipulationFeedback.OBSERVING,
                0.30,
                f'Posição livre selecionada: '
                f'x={selected_x_m:.3f}, y={selected_y_m:.3f} m; '
                f'yaw={selected_yaw_deg:.1f}°; '
                f'margem={selected_padding_m:.3f} m; '
                + ('superfície e tags verificadas' if block_apriltags
                 else 'superfície verificada'),
            )
            release_pose = criar_pose(
                float(selected_x_m),
                float(selected_y_m),
                (height_cm + float(tcp_offset_cm)) / 100.0,
                float(selected_yaw_deg),
            )
            return self._release_at_pose(
                goal_handle, PlaceOnTable, release_pose, profile,
                f'mesa com altura de {height_cm:g} cm',
            )

        return self._run(
            PlaceOnTable, goal_handle, 'place_on_table', operation,
            scene_observation=scene_observation,
        )

    def _execute_place_in_container(
        self, goal_handle: Any
    ) -> PlaceInContainer.Result:
        scene_observation = self._new_scene_observation('place_in_container')

        def operation() -> tuple[str, int, Any]:
            color = int(goal_handle.request.container_color)
            colors = {
                PlaceInContainer.Goal.RED: 'vermelho',
                PlaceInContainer.Goal.BLUE: 'azul',
            }
            if color not in colors:
                raise ConfigurationError(f'Cor de contêiner inválida: {color}.')
            profile = self._placement_profile(
                'container', 'Depósito em contêiner')
            if not profile.calibrated_reference:
                raise FeatureUnavailable(
                    "O offset de soltura do perfil 'container' ainda não foi "
                    'calibrado.')
            height_cm = float(goal_handle.request.ws_height_cm)
            if not math.isfinite(height_cm):
                raise ConfigurationError('ws_height_cm deve ser finito.')
            observation = self._observation_state(goal_handle.request)
            self._feedback(
                goal_handle, PlaceInContainer, ManipulationFeedback.OBSERVING,
                0.10,
                f'Buscando contêiner {colors[color]} sobre WS de {height_cm:g} cm',
            )
            self._arm_state(
                observation, 'Preparando câmera para detectar contêiner')
            duration = float(
                self.get_parameter('vision_analysis_duration_s').value)
            try:
                _tags, detections, _table = self._analyze_for_operation(
                    'place_in_container', duration, scene_observation,
                    work_surface_height_m=height_cm / 100.0,
                )
            except OperacaoCancelada:
                raise
            except RuntimeError as error:
                raise PerceptionUnavailable(str(error)) from error
            matches = [
                detection for detection in detections
                if int(detection.color) == color
            ]
            if not matches:
                raise ObjectNotFound(
                    f'Contêiner {colors[color]} não foi encontrado.')
            y_min, y_max = self._container_y_bounds()
            valid_matches = []
            for detection in matches:
                candidate = self._container_release_pose(detection, profile.reference_offset_xyz)
                if y_min <= candidate.pose.position.y <= y_max:
                    valid_matches.append(detection)
            if not valid_matches:
                raise NoFreeSpace(
                    f'Contêiner fora da faixa Y de depósito [{y_min:g}, {y_max:g}] m '
                    f'em {REFERENCIAL_BASE}; movimento de depósito não enviado.')
            selected = min(
                valid_matches,
                key=lambda detection: (
                    bool(detection.partial),
                    math.hypot(float(detection.pose.position.x),
                               float(detection.pose.position.y)),
                ),
            )
            release_pose = self._container_release_pose(
                selected, profile.reference_offset_xyz,
            )
            if selected.partial:
                self._feedback(
                    goal_handle, PlaceInContainer,
                    ManipulationFeedback.OBSERVING, 0.30,
                    'Contêiner cortado: depositando no centro da parte visível',
                )
            return self._release_in_container(
                goal_handle, release_pose,
                f'contêiner {colors[color]}',
                profile.link3_to_link4_max_deg,
            )

        return self._run(
            PlaceInContainer, goal_handle, 'place_in_container', operation,
            scene_observation=scene_observation,
        )

    def _execute_stack(self, goal_handle: Any) -> StackObject.Result:
        return self._execute_tag_relative_placement(
            goal_handle, StackObject, 'stack', 'stack',
            int(goal_handle.request.support_tag_id),
        )

    def _work_surface_z_in_arm_frame(self, height_m: float) -> float:
        """Convert floor-relative surface height to arm_base_link, as in vision."""
        try:
            transform = self._tf_buffer.lookup_transform(
                REFERENCIAL_BASE, self._floor_frame, Time(),
                timeout=Duration(seconds=1.0),
            )
        except TransformException as error:
            raise PerceptionUnavailable(
                f'TF de {self._floor_frame} para {REFERENCIAL_BASE} indisponível '
                'para converter a altura da mesa PP.'
            ) from error
        floor_z = float(transform.transform.translation.z)
        if not math.isfinite(floor_z):
            raise PerceptionUnavailable('TF do chão contém altura inválida.')
        return floor_z + height_m

    def _execute_place_on_precision_table(self, goal_handle: Any):
        return self._execute_tag_relative_placement(
            goal_handle, PlaceOnPrecisionTable, 'place_on_precision_table',
            'precision_table', int(goal_handle.request.reference_tag_id),
        )

    def _execute_tag_relative_placement(
        self, goal_handle: Any, action_type: Any, operation_name: str,
        profile_name: str, reference_tag_id: int,
    ):
        scene_observation = self._new_scene_observation(operation_name)

        def operation() -> tuple[str, int, Any]:
            if reference_tag_id < 0:
                raise ConfigurationError(
                    'reference_tag_id não pode ser negativo.'
                )
            selected_profile = (
                'precision_table_front'
                if profile_name == 'precision_table' and goal_handle.request.use_front_place
                else profile_name
            )
            profile = self._placement_profile(selected_profile, 'Depósito relativo à AprilTag')
            if not profile.calibrated_reference:
                raise FeatureUnavailable(
                    f"O offset do perfil '{selected_profile}' ainda não foi calibrado."
                )
            release_z = None
            if profile_name == 'precision_table':
                height_cm = float(goal_handle.request.ws_height_cm)
                if not math.isfinite(height_cm):
                    raise ConfigurationError('ws_height_cm deve ser finito.')
                if profile.tcp_release_offset_cm is None:
                    raise FeatureUnavailable(
                        f'Preencha tcp_release_offset_cm no perfil {selected_profile} '
                        'antes do depósito na PP.'
                    )
                release_z = (height_cm + profile.tcp_release_offset_cm) / 100.0
            observation = self._observation_state(goal_handle.request)
            self._feedback(
                goal_handle, action_type, ManipulationFeedback.OBSERVING,
                0.15,
                f'Localizando referência {reference_tag_id} pela AprilTag',
            )
            self._arm_state(observation, 'Preparando câmera para depósito relativo à tag')
            duration = float(self.get_parameter('vision_analysis_duration_s').value)
            request = goal_handle.request
            use_previous_pose = (
                profile_name == 'stack' and request.has_previous_placed_pose
                and not self.get_parameter('stack_use_previous_cube_tag').value
            )
            try:
                tags, _containers, _table = self._analyze_for_operation(
                    operation_name, duration, scene_observation,
                    work_surface_height_m=(float(goal_handle.request.ws_height_cm) / 100.0),
                    apriltag_max_depth_m=(
                        goal_handle.request.apriltag_max_depth_m),
                )
                if not use_previous_pose:
                    x, y, z, yaw = self._motion.pose_da_april_tag(
                        tags, reference_tag_id, duration)
            except RuntimeError as error:
                if 'não encontrada' in str(error).lower():
                    if profile_name == 'stack' and request.has_previous_placed_pose:
                        use_previous_pose = True
                    else:
                        raise ObjectNotFound(str(error)) from error
                else:
                    raise
            if use_previous_pose:
                release_pose = copy.deepcopy(request.previous_placed_pose)
                position = release_pose.pose.position
                orientation = release_pose.pose.orientation
                if (release_pose.header.frame_id != REFERENCIAL_BASE
                        or not all(math.isfinite(v) for v in (
                            position.x, position.y, position.z,
                            orientation.x, orientation.y, orientation.z, orientation.w))
                        or not math.isclose(sum(v * v for v in (
                            orientation.x, orientation.y, orientation.z, orientation.w)),
                            1.0, abs_tol=1e-3)):
                    raise ConfigurationError('Pose anterior de empilhamento inválida.')
                dx, dy, dz = profile.missing_tag_offset_xyz
                position.x += dx
                position.y += dy
                position.z += dz
                self._feedback(
                    goal_handle, action_type, ManipulationFeedback.APPROACHING, 0.30,
                    f'Usando último empilhamento como referência (AprilTag {reference_tag_id}) '
                    f'com offset XYZ {profile.missing_tag_offset_xyz} m.',
                )
                return self._release_at_pose(
                    goal_handle, action_type, release_pose, profile,
                    f'empilhamento por pose anterior (AprilTag {reference_tag_id})',
                )
            dx, dy, dz = profile.reference_offset_xyz
            release_yaw = normalizar_angulo_de_pegada(yaw) + profile.yaw_offset_deg
            if profile_name == 'precision_table':
                # Orient the tag's perpendicular toward the arm origin so that
                # positive local Y selects the nearer of the two sides.
                tag_yaw_rad = math.radians(yaw)
                cos_yaw, sin_yaw = math.cos(tag_yaw_rad), math.sin(tag_yaw_rad)
                normal_x, normal_y = -sin_yaw, cos_yaw
                if x * normal_x + y * normal_y > 0.0:
                    normal_x, normal_y = -normal_x, -normal_y
                dx, dy = cos_yaw * dx + normal_x * dy, sin_yaw * dx + normal_y * dy
                release_yaw = normalizar_angulo_de_pegada(yaw + profile.yaw_offset_deg)
            if goal_handle.request.require_alignment:
                raise PickRecoveryRequired(
                    'Tag de referência localizada; alinhamento da base solicitado antes do depósito.',
                    criar_pose(x, y, z, yaw),
                    action_type.Result.RECOVERY_ALIGNMENT_REQUIRED,
                )
            if profile_name == 'precision_table' and getattr(request, 'require_empty_slot', False):
                if (not math.isfinite(request.occupancy_radius_m)
                        or request.occupancy_radius_m <= 0):
                    raise ConfigurationError('Verificação PP exige raio positivo.')
                blockers = [tag.id for tag in tags
                            if tag.id not in {reference_tag_id, request.held_tag_id}
                            and math.hypot(tag.pose.position.x - (x + dx),
                                           tag.pose.position.y - (y + dy)) <= request.occupancy_radius_m]
                if blockers:
                    raise NoFreeSpace(f'Cavidade PP ocupada por {blockers}; depósito recusado.')
            self._feedback(
                goal_handle, action_type, ManipulationFeedback.APPROACHING,
                0.35, f'Referência {reference_tag_id} localizada; calculando pose para {operation_name}',
            )
            release_pose = criar_pose(
                x + dx,
                y + dy,
                self._work_surface_z_in_arm_frame(release_z)
                if release_z is not None else z + dz,
                release_yaw,
            )
            release = (
                self._release_front_at_pose
                if profile_name == 'precision_table' and request.use_front_place
                else self._release_at_pose
            )
            return release(
                goal_handle, action_type, release_pose, profile,
                f'{profile_name} relativo à AprilTag {reference_tag_id}',
            )

        return self._run(
            action_type, goal_handle, operation_name, operation,
            scene_observation=scene_observation,
        )

    def _execute_place_on_shelf(
        self, goal_handle: Any
    ) -> PlaceOnShelf.Result:
        def operation() -> tuple[str, int]:
            profile = self._placement_profile('shelf', 'Depósito na prateleira')
            if profile.strategy != 'named_state' or not profile.named_state:
                raise FeatureUnavailable(
                    "O perfil 'shelf' ainda não possui pose fixa calibrada."
                )
            self._feedback(
                goal_handle, PlaceOnShelf, ManipulationFeedback.APPROACHING,
                0.40, 'Movendo para a pose fixa da prateleira',
            )
            self._arm_state(profile.named_state, 'Posicionando sobre a prateleira')
            self._feedback(
                goal_handle, PlaceOnShelf, ManipulationFeedback.RELEASING,
                0.72, 'Liberando objeto na prateleira',
            )
            self._commit_gripper_transition(
                'open', 'Abrindo a garra na prateleira',
                ManipulationResult.LOCATION_DESTINATION,
            )
            observation = self._profiles.pickup_profile('shelf_front').observation_state
            self._arm_state(observation, 'Preparando observação da SH após o depósito')
            return (
                'Objeto depositado na prateleira.',
                ManipulationResult.LOCATION_DESTINATION,
            )

        return self._run(
            PlaceOnShelf, goal_handle, 'place_on_shelf', operation
        )

    def _execute_place_at_pose(self, goal_handle: Any) -> PlaceAtPose.Result:
        def operation() -> tuple[str, int, Any]:
            release_pose = copy.deepcopy(goal_handle.request.release_pose)
            self._validate_target_pose(release_pose)
            profile = self._placement_profile('explicit_pose', 'Depósito em pose')
            return self._release_at_pose(
                goal_handle, PlaceAtPose, release_pose, profile,
                'pose explícita',
            )

        return self._run(
            PlaceAtPose, goal_handle, 'place_at_pose', operation
        )

    def _execute_prepare(self, goal_handle: Any) -> PrepareManipulator.Result:
        mode = int(goal_handle.request.mode)

        def operation() -> tuple[str, int]:
            if mode in (
                PrepareManipulator.Goal.NAVIGATION,
                PrepareManipulator.Goal.SAFE_HOLD,
            ):
                self._safe(bool(goal_handle.request.gripper_loaded))
                description = 'Manipulador recolhido para navegação.'
            elif mode == PrepareManipulator.Goal.OBSERVATION:
                profile = self._profiles.pickup_profile(goal_handle.request.profile)
                observation = self._observation_state(goal_handle.request, profile.name)
                self._arm_state(observation, f'Preparando observação: {profile.name}')
                description = f'Manipulador preparado para observar: {profile.name}.'
            else:
                raise ConfigurationError(f'Modo de preparação inválido: {mode}.')
            return description, ManipulationResult.LOCATION_UNKNOWN

        return self._run(
            PrepareManipulator, goal_handle, 'prepare', operation
        )

    def destroy_node(self):
        """Cancel child work before destroying the ROS node."""
        self._cancel_event.set()
        if getattr(self, '_base_motion_active', None) is not None and self._base_motion_active.is_set():
            self._publish_base_velocity(0.0, 0.0, 0.0)
        self._motion.cancelar_objetivo_ativo()
        self._motion.parar_monitoramento_dos_estados()
        for server in self._servers:
            server.destroy()
        self._tf_listener.unregister()
        return super().destroy_node()


def _spin_executor(executor: Any, node: Node) -> None:
    """Keep spinning when an entity is removed from a concurrent wait set."""
    while rclpy.ok():
        try:
            executor.spin_once()
        except ExternalShutdownException:
            raise
        except InvalidHandle as error:
            if not rclpy.ok():
                break
            node.get_logger().debug(
                'Entidade ROS removida durante a atualização do executor: '
                f'{error}'
            )
        except Exception as error:
            if not rclpy.ok():
                break
            node.get_logger().error(f'Falha em callback ROS; executor continua ativo: {error}')
            threading.Event().wait(0.05)


def main(args=None) -> int:
    """Run the manipulation server in an executor that can service child actions."""
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=4)
    exit_code = 0
    try:
        node = ManipulationServer()
        executor.add_node(node)
        _spin_executor(executor, node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as error:
        if node is not None:
            node.get_logger().fatal(f'Falha fatal no servidor de manipulação: {error}')
        else:
            print(f'Falha fatal no servidor de manipulação: {error}')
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
