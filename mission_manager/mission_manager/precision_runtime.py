"""Reactive PP organization with role-separated perception and two cargo slots."""
import math
from types import SimpleNamespace

from .errors import DestinationUnavailable, StepFailed, PrecisionSlotOccupied, PrecisionObjectAlreadyCorrect, PrecisionTaskFailed
from .models import Step, DeliveryOutcome, SlotMovement
from .precision_perception import slot_occupant
from .world_state import EMPTY
from .resilience import MissionResilience


class PrecisionRuntime(MissionResilience):
    def _area_pickup_config(self):
        area = getattr(self._arena, 'service_areas', {}).get(
            getattr(self, '_current_location', ''))
        return getattr(area, 'pickup_recovery', None) or self._arena.pickup_recovery

    def _search_position_blocked(self, wall: float, lateral: float) -> bool:
        """Skip consecutive searches beyond the last lateral protection stop."""
        limit = getattr(self, '_last_search_protection_limit', None)
        if limit is None or self._current_wall_distance_mm is None:
            return False
        area, stopped_wall, stopped_lateral, direction = limit
        config = self._area_pickup_config()
        if (area != self._current_location
                or abs(self._current_lateral_position_mm - stopped_lateral) > config.travel_tolerance_mm
                or abs(wall - stopped_wall) > config.wall_tolerance_mm):
            return False
        blocked = direction * (lateral - stopped_lateral) > config.travel_tolerance_mm
        if blocked:
            self.get_logger().info(
                f'Busca lateral em {lateral:.0f} mm dispensada: a ultima '
                f'movimentacao nesse sentido parou por protecao em '
                f'{stopped_lateral:.1f} mm de {area}.')
        return blocked

    def _pp_observe_retry(self):
        error = self._retry_operation(self._observe_visit, 'Percepção PP')
        if error is not None:
            raise StepFailed(f'Percepção PP indisponível: {error}')

    def _pp_seek_for_object(self, reference, tag_id, visit):
        if hasattr(self, '_begin_destination_search'):
            self._begin_destination_search('apriltags')
        observed = []
        error = self._retry_operation(
            lambda: observed.append(self._pp_seek_reference(reference)),
            f'Busca da referência PP {reference} para cubo {tag_id}',
            passthrough=(DestinationUnavailable,))
        if error is not None:
            raise PrecisionTaskFailed(Step(visit.visit_id, 'place_on_precision_table',
                                          tag_id=tag_id, reference_tag_id=reference), error)
        return observed[-1]

    def _pp_fallback_for_object(self, goal_handle, plan, visit, tag_id, reference):
        """A missing PP reference sends its cube to the common fallback."""
        known, held, cargo = self._world_state.snapshot()
        if known and held == EMPTY:
            slot = next((slot for slot, cube in cargo.items() if cube == tag_id), None)
            if slot is not None:
                self._pp_run_operation(goal_handle, plan, visit, 'retrieve', tag_id=tag_id, slot_id=slot)
        step = Step(f'{visit.visit_id}_pp_fallback_{tag_id}', 'place_on_precision_table',
                    tag_id=tag_id, reference_tag_id=reference)
        self._report_scheduled_operation(goal_handle, plan, step, step.step_id,
                                         f'PP: referência {reference} ausente; fallback do cubo {tag_id}')
        _, _, cargo = self._world_state.snapshot()
        error = self._retry_operation(
            lambda: self._execute_place_fallback(
                step, tag_id, float(self._arena.service_areas[self._current_location].height_cm),
                self._manipulation_timeout()),
            step.step_id, expected=SimpleNamespace(gripper=EMPTY, slots=tuple(cargo.values())))
        if error is not None:
            raise PrecisionTaskFailed(step, error)
        self._completed_steps += 1
        self._last_pp_scene = None
        self._delivery_outcomes.append(DeliveryOutcome(
            step.step_id, tag_id, visit.target, step.action, 'place_on_table_fallback'))
        raise PrecisionTaskFailed(step, 'Referência PP ausente após busca completa; cubo depositado no fallback.')

    def _is_precision_area(self):
        arena = getattr(self, '_arena', None)
        area = arena.service_areas.get(getattr(self, '_current_location', '')) if arena else None
        return area is not None and area.area_type == 'PP'

    def _configure_pp_goal(self, goal):
        if self._is_precision_area():
            config = self._arena.precision_perception
            goal.classify_pp_tags = True
            goal.pp_reference_z_m = config.reference_z_m
            goal.pp_reference_z_tolerance_m = config.reference_z_tolerance_m

    def _pp_scene(self):
        scene = getattr(self, '_last_pp_scene', None)
        if (scene is None or scene[0] != self._current_location
                or self._current_wall_distance_mm is None
                or abs(scene[1] - self._current_wall_distance_mm) > 1
                or abs(scene[2] - self._current_lateral_position_mm) > 1):
            raise StepFailed('PP: ocupação exige observação nova na posição atual.')
        self._pp_update_verified(scene[3], scene[4])
        return scene[3], scene[4]

    def _pp_update_verified(self, references, objects):
        """Recognize correct pairs from every new scene, including search images."""
        if not getattr(self, '_pp_organizing', False):
            return
        final = getattr(self, '_pp_final_state', {})
        verified = getattr(self, '_pp_verified', set())
        _known, held, cargo = self._world_state.snapshot()
        on_robot = {cube for cube in cargo.values() if cube != EMPTY}
        if held != EMPTY:
            on_robot.add(held)
        if not hasattr(self, '_pp_expected_occupancy'):
            self._pp_expected_occupancy = {}
        table_objects = {tag: obj for tag, obj in objects.items() if tag not in on_robot}
        for reference in references:
            try:
                self._pp_expected_occupancy[reference] = slot_occupant(
                    reference, references, table_objects, self._arena.precision_perception)
            except StepFailed:
                self._pp_expected_occupancy.pop(reference, None)
        for target, desired in final.items():
            if target not in references or desired in on_robot:
                continue
            try:
                occupant = slot_occupant(target, references, objects,
                                         self._arena.precision_perception)
            except StepFailed:
                # An ambiguous pair is not evidence of a correct placement.
                verified.discard(target)
                continue
            if occupant == desired:
                verified.add(target)
            elif occupant is not None:
                verified.discard(target)

    def _pp_skip_confirmed_pick(self, tag_id):
        if getattr(self, '_pp_skip_correct_pick_tag', None) != tag_id:
            return
        try:
            self._pp_scene()
        except StepFailed:
            pass
        for target, desired in getattr(self, '_pp_final_state', {}).items():
            if desired == tag_id and target in getattr(self, '_pp_verified', set()):
                raise PrecisionObjectAlreadyCorrect(f'PP: objeto {tag_id} já está no alojamento {target}.')

    def _pp_search_points(self):
        config = self._area_pickup_config()
        area = self._arena.service_areas[self._current_location]
        points = []
        for wall, positions in ((area.alignment.distance_mm, config.search_positions_mm),
                                (config.safety_search_distance_mm, config.safety_search_positions_mm)):
            for lateral in sorted(positions, key=lambda p: abs(p - self._current_lateral_position_mm)):
                if (wall, lateral) not in points:
                    points.append((wall, lateral))
        return points

    def _pp_record_reference_view(self, references):
        """Fixed-reference visibility survives cube pickup and cargo transfers."""
        if not hasattr(self, '_pp_reference_views'):
            self._pp_reference_views = {}
        key = (self._current_location, self._current_wall_distance_mm,
               self._current_lateral_position_mm, bool(getattr(self, '_search_led_off', False)))
        self._pp_reference_views[key] = frozenset(references)
        if getattr(self, '_pp_organizing', False):
            if not hasattr(self, '_pp_selection_views'):
                self._pp_selection_views = set()
            self._pp_selection_views.add(key)

    def _pp_reference_view_excludes(self, tag_id, wall, lateral, tolerance=1):
        for (area, observed_wall, observed_lateral, led_off), ids in reversed(
                tuple(getattr(self, '_pp_reference_views', {}).items())):
            if (area == self._current_location
                    and led_off == bool(getattr(self, '_search_led_off', False))
                    and abs(observed_wall - wall) <= tolerance
                    and abs(observed_lateral - lateral) <= tolerance):
                return tag_id not in ids
        return False

    def _pp_move_to_next_search_point(self, tag_id, *, reference, attempted):
        # Each recovery owns its attempts. Object-search history must not suppress
        # a fresh reference search, or searches after a cargo/base movement.
        for wall, lateral in self._pp_search_points():
            if ((wall, lateral) in attempted
                    or self._search_position_blocked(wall, lateral)):
                continue
            attempted.add((wall, lateral))
            self._check_canceled()
            self._pp_aligned_reference = None
            self._move_to_table_position(wall, lateral,
                                        f'busca PP da {"referência" if reference else "objeto"} {tag_id}')
            return True
        return False

    def _pp_scan_for(self, tag_id, *, reference, attempted=None, deferred=None):
        """Search all configured viewpoints before reporting a missing tag."""
        attempted = set() if attempted is None else attempted
        while True:
            while self._pp_move_to_next_search_point(tag_id, reference=reference, attempted=attempted):
                self._pp_observe_retry()
                refs, objects = self._pp_scene()
                if tag_id is None or tag_id in (refs if reference else objects):
                    return
            if not deferred:
                break
            # Only after every unexplored viewpoint failed, retry old negatives:
            # pickup can have uncovered a previously occluded fixed reference.
            attempted.difference_update(deferred)
            deferred = None
        if reference and self._area_pickup_config().safety_search_positions_mm:
            # Normal PP search already examined the configured geometry. Finish
            # the detector's safety phases, including the view with LED off.
            while self._move_to_next_safety_position('apriltags'):
                self._pp_observe_retry()
                refs, _objects = self._pp_scene()
                if tag_id in refs:
                    return
        error_type = DestinationUnavailable if reference else StepFailed
        raise error_type(f'PP: {"referência" if reference else "objeto"} {tag_id} não encontrado após busca.')

    def _pp_destination_is_aligned(self, tag_id):
        aligned = getattr(self, '_pp_aligned_reference', None)
        config = self._area_pickup_config()
        return (aligned is not None and aligned[:2] == (self._current_location, tag_id)
                and self._current_wall_distance_mm is not None
                and abs(aligned[2] - self._current_wall_distance_mm) <= config.wall_tolerance_mm
                and abs(aligned[3] - self._current_lateral_position_mm) <= config.travel_tolerance_mm)

    def _pp_seek_reference(self, tag_id):
        attempted = set()
        config = self._area_pickup_config()
        memory = getattr(self, '_pp_reference_observations', {}).get((self._current_location, tag_id))
        deferred = set()
        if memory is None:
            for wall, lateral in self._pp_search_points():
                if self._pp_reference_view_excludes(tag_id, wall, lateral):
                    attempted.add((wall, lateral))
            deferred = attempted.copy()
            if self._pp_reference_view_excludes(tag_id, self._current_wall_distance_mm,
                                               self._current_lateral_position_mm):
                self._pp_scan_for(tag_id, reference=True, attempted=attempted, deferred=deferred)
                deferred = set()
                memory = self._pp_reference_observations[(self._current_location, tag_id)]
        while True:
            if memory is not None:
                wall, lateral = self._precision_memory_destination(memory)
                moved = (abs(wall - self._current_wall_distance_mm) > config.wall_tolerance_mm
                         or abs(lateral - self._current_lateral_position_mm) > config.travel_tolerance_mm)
                if moved:
                    self._move_to_table_position(wall, lateral, f'alinhamento PP pela referência {tag_id}')
                    self._pp_observe_retry()
            else:
                wall = lateral = None
            # Reuse an existing scene when no movement/transfer invalidated it.
            try:
                refs, objects = self._pp_scene()
            except StepFailed:
                self._pp_observe_retry()
                refs, objects = self._pp_scene()
            if tag_id not in refs:
                self._pp_aligned_reference = None
                # This camera snapshot already examined the current search point.
                for point in self._pp_search_points():
                    if (abs(point[0] - self._current_wall_distance_mm) <= config.wall_tolerance_mm
                            and abs(point[1] - self._current_lateral_position_mm) <= config.travel_tolerance_mm):
                        attempted.add(point)
                self._pp_scan_for(tag_id, reference=True, attempted=attempted, deferred=deferred)
                deferred = set()
                memory = self._pp_reference_observations[(self._current_location, tag_id)]
                continue
            if memory is None:
                memory = self._pp_reference_observations[(self._current_location, tag_id)]
                continue  # Align once from the newly discovered pose.
            occupant = slot_occupant(tag_id, refs, objects, self._arena.precision_perception)
            if (abs(wall - self._current_wall_distance_mm) <= config.wall_tolerance_mm
                    and abs(lateral - self._current_lateral_position_mm) <= config.travel_tolerance_mm):
                self._pp_aligned_reference = (self._current_location, tag_id,
                                              self._current_wall_distance_mm, self._current_lateral_position_mm)
            else:
                self._pp_aligned_reference = None
            return occupant

    def _pp_find_object(self, tag_id):
        try:
            _refs, objects = self._pp_scene()
        except StepFailed:
            self._pp_observe_retry()
            _refs, objects = self._pp_scene()
        if tag_id in objects:
            return
        if self._position_from_memory(tag_id) is not None:
            self._pp_observe_retry()
            _refs, objects = self._pp_scene()
            if tag_id in objects:
                return
        self._pp_scan_for(tag_id, reference=False)

    def _pp_run_operation(self, goal_handle, plan, visit, action, *, tag_id=None,
                          reference_tag_id=None, slot_id=None):
        self._check_canceled()
        step = Step(f'{visit.visit_id}_pp_{self._completed_steps}_{action}_{tag_id}', action,
                    tag_id=tag_id, reference_tag_id=reference_tag_id, slot_id=slot_id)
        self._report_scheduled_operation(goal_handle, plan, step, step.step_id,
                                         f'PP: {action} objeto {tag_id}, referência {reference_tag_id}')
        sources = [reference for reference, cube in
                   getattr(self, '_pp_expected_occupancy', {}).items() if cube == tag_id]
        _, _, before_cargo = self._world_state.snapshot()
        expected_cargo = dict(before_cargo)
        if action == 'store':
            expected_cargo[slot_id] = tag_id
        elif action == 'retrieve':
            expected_cargo[slot_id] = EMPTY
        expected = SimpleNamespace(gripper=tag_id if action in {'pick', 'retrieve'} else EMPTY,
                                   slots=tuple(expected_cargo.values()))
        def execute():
            movement = (self._pp_transfer_movement(reference_tag_id)
                        if action in {'store', 'retrieve'} and reference_tag_id is not None else None)
            if movement is None:
                self._execute_step(step)
            else:
                self._execute_step(step, slot_movement=movement)
        if action == 'retrieve':
            error = self._retry_retrieve(execute, step, expected=expected)
        else:
            error = self._retry_operation(
                execute, step.step_id, expected=expected,
                before_retry=lambda: self._refresh_failed_step(step),
                passthrough=(PrecisionSlotOccupied, PrecisionObjectAlreadyCorrect))
        if error is not None:
            raise PrecisionTaskFailed(step, error)
        known, held, cargo = self._world_state.snapshot()
        correct = {'pick': held == tag_id, 'store': held == EMPTY and cargo.get(slot_id) == tag_id,
                   'retrieve': held == tag_id and cargo.get(slot_id) == EMPTY,
                   'place_on_precision_table': held == EMPTY}[action]
        if not known or not correct:
            raise StepFailed(f'PP: efeito físico de {action} não confirmado.')
        self._completed_steps += 1
        self._last_pp_scene = None
        if action == 'pick':
            self._tag_observations.pop((self._current_location, tag_id), None)
            if len(sources) == 1:
                source = sources[0]
                self._pp_expected_occupancy[source] = None
                getattr(self, '_pp_verified', set()).discard(source)
                if source in getattr(self, '_pp_final_state', {}) and self._pp_final_state[source] is None:
                    self._pp_verified.add(source)
        if action == 'place_on_precision_table':
            if getattr(self, '_last_delivery_action', None) == 'place_on_table_fallback':
                self._delivery_outcomes.append(DeliveryOutcome(
                    step.step_id, tag_id, visit.target, action, 'place_on_table_fallback'))
                raise PrecisionTaskFailed(step, 'Destino PP ausente após busca completa; cubo depositado no fallback.')
            self._pp_expected_occupancy[reference_tag_id] = tag_id
            self._delivery_outcomes.append(DeliveryOutcome(step.step_id, tag_id, visit.target,
                                                          action, action, reference_tag_id=reference_tag_id))

    def _pp_transfer_movement(self, reference_tag_id):
        memory = getattr(self, '_pp_reference_observations', {}).get((self._current_location, reference_tag_id))
        if memory is None:
            # A search viewpoint is a valid next movement even before the fixed
            # reference is discovered. Perception waits for both actions to end.
            config = self._area_pickup_config()
            for wall, lateral in self._pp_search_points():
                if self._search_position_blocked(wall, lateral):
                    continue
                if self._pp_reference_view_excludes(reference_tag_id, wall, lateral,
                                                    tolerance=min(config.wall_tolerance_mm,
                                                                  config.travel_tolerance_mm)):
                    continue
                if (abs(wall - self._current_wall_distance_mm) <= config.wall_tolerance_mm
                        and abs(lateral - self._current_lateral_position_mm) <= config.travel_tolerance_mm):
                    continue
                return SlotMovement(wall, lateral)
            return None
        wall, lateral = self._precision_memory_destination(memory)
        config = self._area_pickup_config()
        if (abs(wall - self._current_wall_distance_mm) <= config.wall_tolerance_mm
                and abs(lateral - self._current_lateral_position_mm) <= config.travel_tolerance_mm):
            return None
        return SlotMovement(wall, lateral)

    def _pp_pick_store(self, goal_handle, plan, visit, tag_id, *, observed=False, skip_if_correct=False,
                       destination_reference=None):
        if tag_id in getattr(self, '_pp_failed_tags', set()):
            raise PrecisionTaskFailed(Step(visit.visit_id, 'pick', tag_id=tag_id),
                                      'Objeto já abandonado nesta visita PP.')
        known, held, cargo = self._world_state.snapshot()
        free = next((slot for slot, tag in cargo.items() if tag == EMPTY), None)
        if not known or held != EMPTY or free is None:
            raise StepFailed('PP: é necessário um compartimento livre antes de retirar o ocupante.')
        if observed:
            try:
                _refs, objects = self._pp_scene()
            except StepFailed:
                objects = {}
            if tag_id not in objects:
                error = self._retry_operation(lambda: self._pp_find_object(tag_id),
                                              f'Busca PP do cubo {tag_id}')
                if error is not None:
                    raise PrecisionTaskFailed(Step(visit.visit_id, 'pick', tag_id=tag_id), error)
        else:
            error = self._retry_operation(lambda: self._pp_find_object(tag_id),
                                          f'Busca PP do cubo {tag_id}')
            if error is not None:
                raise PrecisionTaskFailed(Step(visit.visit_id, 'pick', tag_id=tag_id), error)
        # The immediate pick must consume the supplied pose without normal base alignment.
        self._pp_direct_pick_tag = tag_id
        self._pp_skip_correct_pick_tag = tag_id if skip_if_correct else None
        try:
            self._pp_skip_confirmed_pick(tag_id)
            self._pp_run_operation(goal_handle, plan, visit, 'pick', tag_id=tag_id)
        except PrecisionObjectAlreadyCorrect:
            return None
        finally:
            self._pp_direct_pick_tag = None
            self._pp_skip_correct_pick_tag = None
        self._pp_run_operation(goal_handle, plan, visit, 'store', tag_id=tag_id, slot_id=free,
                               reference_tag_id=destination_reference)
        self._pp_owned_slots.add(free)
        return free

    def _pp_known_wrong_object(self, destinations, verified, *, visible_only=False):
        """Prioritize a seen wrong cube using coordinates corrected for base motion."""
        config = self._arena.precision_perception
        visible = self._pp_scene()[1] if visible_only else None
        candidates = sorted(self._tag_observations.items(), key=lambda item: (
            (bool(getattr(self, '_pp_failed_tags', set())) and
             getattr(self, '_pp_expected_occupancy', {}).get(destinations.get(item[0][1]), EMPTY) is not None),
            abs(item[1].pickup_lateral_position_mm - self._current_lateral_position_mm), item[0]))
        for (area, tag), obj in candidates:
            if area != self._current_location or tag not in destinations or destinations[tag] in verified:
                continue
            if visible is not None and tag not in visible:
                continue
            ref = self._pp_reference_observations.get((area, destinations[tag]))
            if ref is None:
                # Its destination is guaranteed to exist; find it after pickup.
                return tag
            # FollowWall lateral is opposite base X; wall distance adds to tag Y.
            op, rp = obj.detection.pose.position, ref.detection.pose.position
            ox = op.x - obj.lateral_position_mm / 1000
            oy = op.y + obj.wall_distance_mm / 1000
            rx = rp.x - ref.lateral_position_mm / 1000 + config.slot_offset_x_m
            ry = rp.y + ref.wall_distance_mm / 1000 + config.slot_offset_y_m
            if math.hypot(ox - rx, oy - ry) > config.occupancy_radius_m:
                return tag
        return None

    def _pp_select_work(self, final, destinations, verified):
        """Scan for useful work rather than search a predetermined object ID."""
        config = self._area_pickup_config()
        attempted = {point for point in self._pp_search_points()
                     if any(area == self._current_location
                            and led == bool(getattr(self, '_search_led_off', False))
                            and abs(wall - point[0]) <= config.wall_tolerance_mm
                            and abs(lateral - point[1]) <= config.travel_tolerance_mm
                            for area, wall, lateral, led in getattr(self, '_pp_selection_views', set()))}
        deferred = attempted.copy()
        while True:
            try:
                refs, objects = self._pp_scene()
            except StepFailed:
                refs = objects = None
            if refs is not None:
                self._pp_record_reference_view(refs)
                for point in self._pp_search_points():
                    if (abs(point[0] - self._current_wall_distance_mm) <= config.wall_tolerance_mm
                            and abs(point[1] - self._current_lateral_position_mm) <= config.travel_tolerance_mm):
                        attempted.add(point)
                        deferred.discard(point)
            if len(verified) == len(final):
                return None
            # Prefer a wrong cube visible here before traveling to cached ones.
            cube = (self._pp_known_wrong_object(destinations, verified, visible_only=True)
                    if refs is not None else None)
            if cube is not None:
                return cube, destinations[cube], False
            for target, desired in final.items():
                if desired is None and target not in verified and refs is not None and target in refs:
                    occupant = slot_occupant(target, refs, objects, self._arena.precision_perception)
                    if occupant is not None:
                        return occupant, target, True
            cube = self._pp_known_wrong_object(destinations, verified)
            if cube is not None:
                return cube, destinations[cube], False
            if not self._pp_move_to_next_search_point(None, reference=False, attempted=attempted):
                if deferred:
                    # Explore unseen regions first; old pictures may have missed
                    # an occluded pair. Revisit those points only once, if needed.
                    attempted.difference_update(deferred)
                    deferred.clear()
                    continue
                missing = [str(desired) for target, desired in final.items()
                           if target not in verified and desired is not None]
                if missing:
                    raise StepFailed(f'PP: objeto {", ".join(missing)} não encontrado '
                                     'ou posição correta não confirmada após busca de organização.')
                raise StepFailed('PP: alojamentos vazios exigidos não confirmados após busca de organização.')
            self._pp_observe_retry()

    def _pp_surplus_destination(self, final):
        """An unrequested cube may use an unspecified cavity, never the tabletop."""
        if len(final) == 7:
            return None  # Every cavity is prescribed; there is no unspecified destination to search.
        refs = self._pp_reference_observations
        candidates = [tag for (area, tag) in refs if area == self._current_location and tag not in final
                      and tag not in getattr(self, '_pp_abandoned_references', set())]
        config = self._area_pickup_config()
        area = self._arena.service_areas[self._current_location]
        if not candidates:
            for lateral in config.search_positions_mm:
                if self._search_position_blocked(area.alignment.distance_mm, lateral):
                    continue
                self._move_to_table_position(area.alignment.distance_mm, lateral, 'busca dos 7 alojamentos PP')
                self._pp_observe_retry()
            candidates = [tag for (area_id, tag) in refs if area_id == self._current_location and tag not in final
                          and tag not in getattr(self, '_pp_abandoned_references', set())]
        for reference in candidates:
            if self._pp_seek_reference(reference) is None:
                return reference
        return None

    def _pp_full_cargo_destination(self, carried, destinations):
        """Drain a full cargo into a vacancy before picking another occupant."""
        examined = set()
        for slot, cube in carried:
            target = destinations.get(cube)
            if target is not None:
                examined.add(target)
                try:
                    occupant = self._pp_seek_reference(target)
                except DestinationUnavailable:
                    continue
                if occupant is None:
                    return slot, cube, target
        # A source cavity was emptied by pickup. It can temporarily buffer a
        # normalized cube when both desired destinations are still occupied.
        attempted = set()
        while True:
            references = list(getattr(self, '_pp_reference_observations', {}))
            for area, target in references:
                if area != self._current_location or target in examined:
                    continue
                examined.add(target)
                try:
                    occupant = self._pp_seek_reference(target)
                except DestinationUnavailable:
                    continue
                if occupant is None:
                    slot, cube = carried[0]
                    return slot, cube, target
            if not self._pp_move_to_next_search_point(None, reference=True, attempted=attempted):
                raise DestinationUnavailable('PP: carga cheia e nenhum alojamento vazio encontrado após busca.')
            self._pp_observe_retry()

    def _run_precision_organization(self, goal_handle, plan, visit):
        known, held, cargo = self._world_state.snapshot()
        if not known or held != EMPTY or sum(tag == EMPTY for tag in cargo.values()) < 2:
            raise StepFailed('Organização PP requer garra vazia e pelo menos dois compartimentos livres.')
        final = dict(visit.pp_final_state)
        destinations = {tag: reference for reference, tag in final.items() if tag is not None}
        verified = set()
        self._pp_final_state = final
        self._pp_verified = verified
        self._pp_owned_slots = set()
        self._pp_aligned_reference = None
        self._pp_organizing = True
        self._pp_reference_views = {}
        self._pp_selection_views = set()
        self._pp_expected_occupancy = {}
        self._pp_failed_tags = set()
        self._pp_abandoned_references = set()
        try:
            self._pp_observe_retry()
            self._pp_scene()
            # Every successful iteration fixes a prescribed cavity, or drains a surplus cube.
            for _iteration in range(84):
                target = None
                try:
                    self._check_canceled()
                    _, _, cargo = self._world_state.snapshot()
                    carried_items = [(slot, tag) for slot, tag in cargo.items()
                                     if tag != EMPTY and slot in self._pp_owned_slots]
                    carried_items.sort(key=lambda item: item[1] not in destinations)
                    carried = carried_items[0] if carried_items else None
                    if len(verified) == len(final) and not carried_items:
                        return
                    if carried:
                        selected_slot, cube = carried
                        target = destinations.get(cube)
                        if (any(tag in destinations for _slot, tag in carried_items)
                                and all(tag != EMPTY for tag in cargo.values())):
                            try:
                                selected_slot, cube, target = self._pp_full_cargo_destination(
                                    carried_items, destinations)
                            except DestinationUnavailable:
                                self._pp_fallback_for_object(goal_handle, plan, visit, cube, target)
                        if target is None:
                            target = self._pp_surplus_destination(final)
                            if target is None:
                                if len(verified) == len(final):
                                    # No unrequested cavity is free: retain surplus internally.
                                    return
                                # Keep the surplus on-board and advance the chain into
                                # a fresh confirmed vacancy using the second compartment.
                                cleared_null = False
                                for candidate, desired in final.items():
                                    if candidate in verified:
                                        continue
                                    occupant = self._pp_seek_reference(candidate)
                                    if occupant == desired:
                                        verified.add(candidate)
                                    elif desired is None:
                                        self._pp_pick_store(goal_handle, plan, visit, occupant, observed=True)
                                        verified.add(candidate)
                                        cleared_null = True
                                        break
                                    elif occupant is None:
                                        target, cube = candidate, desired
                                        selected_slot = self._pp_pick_store(goal_handle, plan, visit, cube)
                                        break
                                if target is None:
                                    if len(verified) == len(final):
                                        return
                                    # A null cavity just cleared may complete the board on the next pass.
                                    if cleared_null:
                                        continue
                                    raise StepFailed('PP: objeto excedente armazenado, sem alojamento livre para continuar.')
                    else:
                        if len(verified) == len(final):
                            return
                        selected = self._pp_select_work(final, destinations, verified)
                        if selected is None:
                            return
                        cube, target, clearing = selected
                        if clearing:
                            self._pp_pick_store(goal_handle, plan, visit, cube, observed=True)
                            verified.add(target)
                            continue
                        selected_slot = self._pp_pick_store(goal_handle, plan, visit, cube, skip_if_correct=True,
                                                            destination_reference=target)
                        if selected_slot is None:
                            continue  # Search proved this pending cube is already correct.
                    # A retained failed cube reduces capacity. Use a confirmed
                    # vacancy as a temporary buffer before collecting an occupant.
                    if getattr(self, '_pp_failed_tags', set()):
                        cargo = self._world_state.snapshot()[2]
                        if all(tag != EMPTY for tag in cargo.values()):
                            owned = [(slot, tag) for slot, tag in cargo.items()
                                     if slot in self._pp_owned_slots and tag not in self._pp_failed_tags]
                            if owned:
                                try:
                                    selected_slot, cube, target = self._pp_full_cargo_destination(owned, destinations)
                                except DestinationUnavailable:
                                    self._pp_fallback_for_object(goal_handle, plan, visit, cube, target)
                    try:
                        occupant = self._pp_seek_for_object(target, cube, visit)
                    except DestinationUnavailable:
                        self._pp_fallback_for_object(goal_handle, plan, visit, cube, target)
                    if occupant is not None:
                        if occupant == cube:
                            raise StepFailed(f'PP: objeto {cube} aparece na carga e no destino; detecção ambígua.')
                        self._pp_pick_store(goal_handle, plan, visit, occupant, observed=True)
                        # Its confirmed pickup clears the slot. Retrieve next; the place
                        # action takes the final snapshot and realigns only if cargo access moved the base.
                    self._pp_run_operation(goal_handle, plan, visit, 'retrieve', tag_id=cube, slot_id=selected_slot,
                                           reference_tag_id=target)
                    try:
                        self._pp_run_operation(goal_handle, plan, visit, 'place_on_precision_table',
                                               tag_id=cube, reference_tag_id=target)
                    except PrecisionSlotOccupied:
                        # Retrieval freed this compartment. Return the held cube to
                        # it, then plan from the new occupancy on the next iteration.
                        verified.discard(target)
                        try:
                            refs, objects = self._pp_scene()
                        except StepFailed:
                            refs = objects = {}
                        for reference in tuple(verified):
                            if reference in refs:
                                try:
                                    occupant = slot_occupant(reference, refs, objects,
                                                             self._arena.precision_perception)
                                except StepFailed:
                                    verified.discard(reference)
                                else:
                                    if occupant != final[reference]:
                                        verified.discard(reference)
                        self._pp_run_operation(goal_handle, plan, visit, 'store',
                                               tag_id=cube, slot_id=selected_slot)
                        continue
                    # Trust the physical release result; no post-deposit camera session.
                    if target in final and final[target] == cube:
                        verified.add(target)
                    else:
                        verified.discard(target)
                except PrecisionTaskFailed as error:
                    failed = error.step
                    self._pp_failed_tags.add(failed.tag_id)
                    self._record_mission_failure(failed, error)
                    # Remove only goals involving this cube or its blocked cavity.
                    abandoned = {reference for reference, desired in final.items()
                                 if desired == failed.tag_id or reference == target}
                    abandoned_tags = {final[reference] for reference in abandoned
                                      if final[reference] is not None}
                    self._pp_failed_tags.update(abandoned_tags)
                    self._pp_abandoned_references.update(abandoned)
                    for reference in abandoned:
                        final.pop(reference, None)
                        verified.discard(reference)
                    destinations = {tag: reference for reference, tag in final.items() if tag is not None}
                    self._pp_final_state = final
                    for slot, cube in self._world_state.snapshot()[2].items():
                        if cube in self._pp_failed_tags:
                            self._pp_owned_slots.discard(slot)
                    self._retain_failed_held_object(goal_handle, plan, visit)
                    for slot, cube in self._world_state.snapshot()[2].items():
                        if cube in self._pp_failed_tags:
                            self._pp_owned_slots.discard(slot)
                    if self._world_state.snapshot()[1] != EMPTY:
                        raise StepFailed('PP: cubo abandonado permanece na garra; demais coletas indisponíveis.')
                    continue
            raise StepFailed('PP: limite de organização atingido sem confirmar final_state.')
        finally:
            self._pp_organizing = False
            self._pp_final_state = {}
            self._pp_verified = set()
            self._pp_skip_correct_pick_tag = None
            known, held, cargo = self._world_state.snapshot()
            self._pp_inventory_pending = (not known or held != EMPTY
                                          or any(tag != EMPTY for tag in cargo.values()))
