"""Post-release PP tilt/alignment checks and bounded correction sessions."""

import copy
from dataclasses import dataclass, replace
import math

from interfaces.action import AnalyzeScene, CorrectPrecisionPlacement
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from manipulation.precision_correction import CorrectionConfig, plan_correction

from .errors import ActionUncertain, MissionCanceled, RetrieveFailed, StepFailed
from .models import Step
from .resilience import MissionResilience
from .world_state import EMPTY


@dataclass(frozen=True)
class PendingPrecisionPlacement:
    step: Step
    area_id: str
    wall_distance_mm: float
    lateral_position_mm: float


class PrecisionPlacementRecovery(MissionResilience):
    def _precision_tilt_threshold(self):
        """Read the sole threshold from manipulation, including runtime changes."""
        self._check_canceled()
        client = self._manipulation_parameters_client
        timeout = self._server_timeout()
        if not client.wait_for_service(timeout_sec=timeout):
            raise StepFailed('Serviço de parâmetros do manipulation_server indisponível.')
        request = GetParameters.Request(names=['precision_correction.tilt_threshold_deg'])
        future = client.call_async(request)
        try:
            response = self._wait_future(future, timeout)
        except MissionCanceled:
            future.cancel()
            raise
        except Exception as error:
            future.cancel()
            raise StepFailed(f'Falha ao consultar limiar de inclinação em manipulation: {error}') from error
        if response is None or len(response.values) != 1:
            raise StepFailed('Manipulation não retornou o limiar de inclinação.')
        value = response.values[0]
        if value.type == ParameterType.PARAMETER_DOUBLE:
            threshold = value.double_value
        elif value.type == ParameterType.PARAMETER_INTEGER:
            threshold = float(value.integer_value)
        else:
            raise StepFailed('Limiar de inclinação ausente ou não numérico em manipulation.')
        if not math.isfinite(threshold) or not 0.0 <= threshold < 90.0:
            raise StepFailed('Limiar de inclinação em manipulation deve estar em [0, 90).')
        return threshold

    def _precision_pending(self):
        if not hasattr(self, '_pending_precision_placements'):
            self._pending_precision_placements = {}
        return self._pending_precision_placements

    def _precision_failure_id(self, area, tag_id):
        return f'pp_tilt_{area}_{tag_id}'

    def _clear_precision_pending(self, key):
        self._precision_pending().pop(key, None)
        failure_id = self._precision_failure_id(*key)
        self._mission_failures = [item for item in getattr(self, '_mission_failures', [])
                                  if item[0] != failure_id]

    def _defer_precision_placement(self, step, reason):
        key = (self._current_location, step.tag_id)
        self._precision_pending()[key] = PendingPrecisionPlacement(
            step, self._current_location, self._current_wall_distance_mm,
            self._current_lateral_position_mm)
        failure_id = self._precision_failure_id(*key)
        self._mission_failures = [item for item in getattr(self, '_mission_failures', [])
                                  if item[0] != failure_id]
        self._record_mission_failure(replace(step, step_id=failure_id), reason)

    def _precision_observe_cube(self, tag_id):
        """Only a newly completed observation can establish absence or tilt."""
        self._last_pp_scene = None
        error = self._retry_operation(
            lambda: self._observe_visit(requested_detectors=AnalyzeScene.Goal.APRILTAGS),
            f'Verificação do cubo PP {tag_id}')
        if error is not None:
            raise StepFailed(f'Não foi possível verificar cubo PP {tag_id}: {error}')
        # _observe_visit stores the exact current frame here. Avoid remembered
        # tag observations: an old detection must never override fresh absence.
        scene = self._last_pp_scene
        if scene is None:
            raise StepFailed('Verificação PP terminou sem uma nova cena válida.')
        detection = scene[4].get(tag_id)
        if detection is None:
            self.get_logger().info(
                f'PP: verificação do cubo {tag_id}: tag ausente em análise válida; '
                'colocação aceita.')
            return None, None
        if detection.header.frame_id != 'arm_base_link':
            raise StepFailed('Verificação PP exige detecção em arm_base_link.')
        threshold = self._precision_tilt_threshold()
        geometry = plan_correction(detection.pose, CorrectionConfig(
            tilt_threshold_deg=threshold))
        self.get_logger().info(
            f'PP: verificação do cubo {tag_id}: inclinação={geometry.tilt_deg:.2f}°, '
            f'limiar={threshold:.2f}°; '
            + ('correção necessária.' if geometry.poses else 'cubo nivelado; verificar alinhamento.'))
        return detection, geometry

    def _precision_placement_ok(self, step, detection, geometry):
        # Tilt always wins: do not require the reference or test XY before pushing.
        if detection is None:
            return True
        if geometry.poses:
            return False
        scene = self._last_pp_scene
        reference = scene[3].get(step.reference_tag_id) if scene is not None else None
        if reference is None:
            self.get_logger().info(
                f'PP: cubo {step.tag_id} visível, mas referência {step.reference_tag_id} '
                'ausente; depósito incorreto, recolher e depositar novamente.')
            return False
        if reference.header.frame_id != 'arm_base_link':
            raise StepFailed('Verificação de alinhamento PP exige referência em arm_base_link.')
        config = self._arena.precision_perception
        ref, obj = reference.pose.position, detection.pose.position
        x = ref.x + config.placement_offset_x_m
        y = ref.y + config.placement_offset_y_m
        distance = math.hypot(obj.x - x, obj.y - y)
        if not math.isfinite(distance):
            raise StepFailed('PP: posição não finita na verificação de alinhamento.')
        aligned = distance <= config.placement_radius_m
        self.get_logger().info(
            f'PP: alinhamento do cubo {step.tag_id} com referência {step.reference_tag_id}: '
            f'erro XY={distance:.4f} m, raio={config.placement_radius_m:.4f} m; '
            + ('colocação aceita.' if aligned else 'recolher e depositar novamente.'))
        return aligned

    @staticmethod
    def _precision_front_high(detection, geometry):
        # Plane height increases opposite its upward normal's XY projection.
        # The near side is the direction from the cube towards the arm origin.
        p = detection.pose.position
        dx, dy, _ = geometry.direction
        return dx*p.x + dy*p.y > 1e-9

    def _precision_push(self, step, detection, timeout):
        known, held, _cargo = self._world_state.snapshot()
        if not known or held != EMPTY:
            raise StepFailed('Correção PP requer garra vazia e carga conhecida.')
        goal = CorrectPrecisionPlacement.Goal()
        goal.tag_id = int(step.tag_id)
        goal.use_observed_detection = True
        goal.observed_detection = copy.deepcopy(detection)
        self._configure_observation_goal(goal)
        self._configure_apriltag_depth(goal)
        # This action pushes an already deposited cube; it never commits an
        # inventory pick/place transition, including on timeout or cancellation.
        self._direct_pick_observation = None
        self._last_pp_scene = None
        result = self._call_action(
            self._correct_precision_client, goal,
            f'Correção PP do cubo {step.tag_id}', timeout,
            allow_unsuccessful_status=True)
        failure = self._manipulation_failure(result)
        if failure is not None:
            raise StepFailed(f'Correção PP do cubo {step.tag_id}: {failure}')

    def _precision_repick_and_place(self, step, timeout, cycle):
        """Preserve inventory transitions while placing back into the same slot."""
        self._check_canceled()
        pick = Step(f'{step.step_id}_correction_pick_{cycle}', 'pick', tag_id=step.tag_id)
        # A tilted or misaligned cube may still count as occupying its slot. Do not apply the
        # organizer's optimization that skips picking an already correct pair.
        skip_tag = getattr(self, '_pp_skip_correct_pick_tag', None)
        self._pp_skip_correct_pick_tag = None
        try:
            self._execute_pick(pick, timeout)
        finally:
            self._pp_skip_correct_pick_tag = skip_tag
        known, held, _ = self._world_state.snapshot()
        if not known or held != step.tag_id:
            raise StepFailed('Coleta de correção PP não confirmou o cubo na garra.')
        getattr(self, '_pp_expected_occupancy', {}).update({step.reference_tag_id: None})
        getattr(self, '_pp_verified', set()).discard(step.reference_tag_id)
        self._pp_aligned_reference = None
        self._last_pp_scene = None
        self._execute_manipulation(replace(step, step_id=f'{step.step_id}_correction_place_{cycle}'))
        known, held, _ = self._world_state.snapshot()
        if not known or held != EMPTY:
            raise StepFailed('Redepósito de correção PP não confirmou garra vazia.')
        if getattr(self, '_last_delivery_action', None) == 'place_on_table_fallback':
            raise StepFailed('Referência PP ausente durante redepósito; cubo foi para fallback.')
        getattr(self, '_pp_expected_occupancy', {}).update({step.reference_tag_id: step.tag_id})

    def _verify_precision_placement(self, step, tag_id, timeout, *, initial_place_done=True):
        if getattr(self, '_precision_correction_active', False):
            return
        step = replace(step, tag_id=int(tag_id))
        key = (self._current_location, int(tag_id))
        self._precision_correction_active = True
        try:
            detection, geometry = self._precision_observe_cube(tag_id)
            if self._precision_placement_ok(step, detection, geometry):
                self._clear_precision_pending(key)
                return
            if not initial_place_done:
                self._precision_repick_and_place(step, timeout, 1)
                detection, geometry = self._precision_observe_cube(tag_id)
            for cycle in range(1, self._precision_placement_cycles + 1):
                self._check_canceled()
                if self._precision_placement_ok(step, detection, geometry):
                    self._clear_precision_pending(key)
                    return
                if geometry.poses:
                    self.get_logger().info(
                        f'PP: cubo {tag_id} inclinado {geometry.tilt_deg:.2f}°, '
                        f'ciclo {cycle}/{self._precision_placement_cycles}.')
                    if self._precision_front_high(detection, geometry):
                        self.get_logger().info(
                            f'PP: cubo {tag_id} com lado próximo do robô elevado; '
                            'recolher e depositar novamente.')
                    else:
                        self._precision_push(step, detection, timeout)
                        detection, geometry = self._precision_observe_cube(tag_id)
                        if self._precision_placement_ok(step, detection, geometry):
                            self._clear_precision_pending(key)
                            return
                if cycle < self._precision_placement_cycles:
                    self._precision_repick_and_place(step, timeout, cycle + 1)
                    detection, geometry = self._precision_observe_cube(tag_id)
            reason = (f'inclinado ({geometry.tilt_deg:.2f}°)' if geometry.poses
                      else 'desalinhado')
            self._defer_precision_placement(step,
                f'Cubo ainda {reason} após {self._precision_placement_cycles} ciclos; '
                f'correção pendente na referência {step.reference_tag_id}.')
        except (MissionCanceled, ActionUncertain, RetrieveFailed):
            raise
        except Exception as error:
            known, held, _cargo = self._world_state.snapshot()
            if not known or held != EMPTY:
                raise
            self._defer_precision_placement(step, str(error))
        finally:
            self._precision_correction_active = False

    def _recover_precision_placements(self, goal_handle, plan):
        """Visit each pending cube once per global mission recovery round."""
        for key, pending in list(self._precision_pending().items()):
            self._check_canceled()
            if key not in self._precision_pending():
                continue
            known, held, _cargo = self._world_state.snapshot()
            if not known or held != EMPTY:
                raise StepFailed('Recuperação PP requer garra vazia e carga conhecida.')
            nav = Step(self._precision_failure_id(*key), 'navigate', target=pending.area_id)
            self._report_scheduled_operation(goal_handle, plan, nav, nav.step_id,
                                             f'Revisitando cubo PP {pending.step.tag_id}')
            try:
                if self._current_location != pending.area_id:
                    error = self._retry_operation(lambda: self._execute_step(nav), nav.step_id)
                    if error is not None:
                        raise StepFailed(str(error))
                with self._search_session():
                    self._move_to_table_position(
                        pending.wall_distance_mm, pending.lateral_position_mm,
                        f'Retorno ao cubo PP {pending.step.tag_id}')
                    self._verify_precision_placement(pending.step, pending.step.tag_id,
                                                     self._manipulation_timeout(),
                                                     initial_place_done=False)
            except (MissionCanceled, ActionUncertain, RetrieveFailed):
                raise
            except Exception as error:
                known, held, _cargo = self._world_state.snapshot()
                if not known or held != EMPTY:
                    raise
                # Keep the original viewpoint when arrival itself failed.
                failure_id = self._precision_failure_id(*key)
                self._mission_failures = [f for f in self._mission_failures if f[0] != failure_id]
                self._record_mission_failure(replace(pending.step, step_id=failure_id), error)
