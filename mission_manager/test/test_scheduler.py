from dataclasses import replace

import pytest

from mission_manager.models import Plan, Step, Visit
from mission_manager.scheduler import Scheduler
from mission_manager.world_state import EMPTY


def mission():
    return Plan('flexible', (
        Visit('ws1', 'WS_1', tuple(Step(f'pick_{i}', 'pick', tag_id=i) for i in (1, 2, 3))),
        Visit('ws2', 'WS_2', (Step('put_1', 'place_on_table', tag_id=1),
                            Step('put_2', 'place_in_container', tag_id=2, container_color='red'),
                            Step('pick_4', 'pick', tag_id=4))),
        Visit('ws3', 'WS_3', (Step('put_3', 'place_on_shelf', tag_id=3),
                            Step('put_4', 'place_on_table', tag_id=4))),
    ), finish=True)


def advance(scheduler, state, action, tag=None):
    return next(c.next_state for c in scheduler.viable_choices(state)
                if c.step.action == action and (tag is None or c.step.tag_id == tag))


def next_stop_plan():
    return Plan('next_stop', (
        Visit('source', 'WS_3', (Step('collect', 'pick', tag_ids=(14, 2)),)),
        Visit('transit', 'WS_4', ()),
        Visit('shelf', 'SH_1', (Step('deliver_2', 'place_on_shelf', tag_ids=(2,)),)),
        Visit('later', 'WS_5', (Step('deliver_14', 'place_on_table', tag_ids=(14,)),)),
    ))


def test_same_analysis_leaves_next_stop_cube_in_gripper():
    scheduler = Scheduler(next_stop_plan(), ('left', 'right'))
    state = scheduler.initial_state
    observations = {('tag', 2): 100, ('tag', 14): 250}
    choice = scheduler.select(state, observations, observed_together=frozenset({2, 14}))
    assert (choice.step.action, choice.step.tag_id) == ('pick', 14)
    state = choice.next_state
    choice = scheduler.select(state, observations)
    assert choice.step.action == 'store'
    state = choice.next_state
    choice = scheduler.select(state, {('tag', 2): 100})
    assert choice.step.tag_id == 2
    state = choice.next_state
    for _ in range(2):
        choice = scheduler.select(state, {})
        assert choice.step.action == 'depart'
        state = choice.next_state
    assert state.gripper == 2 and state.slots == (14, EMPTY)
    assert scheduler.select(state, {}).step.action == 'place_on_shelf'


@pytest.mark.parametrize('together', [frozenset(), frozenset({2}), frozenset({14})])
def test_separate_analyses_preserve_position_ranking(together):
    scheduler = Scheduler(next_stop_plan(), ('left', 'right'))
    choice = scheduler.select(scheduler.initial_state, {('tag', 2): 100, ('tag', 14): 250},
                              observed_together=together)
    assert choice.step.tag_id == 2


def test_next_stop_preference_does_not_override_current_view_or_unseen_cube():
    scheduler = Scheduler(next_stop_plan(), ('left', 'right'))
    state = scheduler.initial_state
    together = frozenset({2, 14})
    assert scheduler.select(state, {('tag', 2): 0, ('tag', 14): 250},
                            observed_together=together).step.tag_id == 2
    assert scheduler.select(state, {('tag', 2): 100},
                            observed_together=together).step.tag_id == 2


@pytest.mark.parametrize('first_slot', ['left', 'right'])
def test_same_tag_from_different_areas_can_deliver_either_stored_cube(first_slot):
    plan = Plan('duplicates', (
        Visit('a', 'WS_1', (Step('p1', 'pick', tag_id=1),)),
        Visit('b', 'WS_2', (Step('p2', 'pick', tag_id=1),)),
        Visit('c', 'WS_3', (Step('d1', 'place_on_table', tag_id=1),)),
        Visit('d', 'WS_4', (Step('d2', 'place_on_table', tag_id=1),)),
    ))
    scheduler = Scheduler(plan, ('left', 'right'))
    state = advance(scheduler, scheduler.initial_state, 'pick', 1)
    state = advance(scheduler, state, 'store')
    state = advance(scheduler, state, 'depart')
    state = advance(scheduler, state, 'pick', 1)
    state = advance(scheduler, state, 'depart')
    state = advance(scheduler, state, 'store')
    assert state.slots == (1, 1)
    state = next(c.next_state for c in scheduler.viable_choices(state)
                 if c.step.action == 'retrieve' and c.step.slot_id == first_slot)
    state = advance(scheduler, state, 'place_on_table', 1)
    state = advance(scheduler, state, 'depart')
    state = advance(scheduler, state, 'retrieve', 1)
    state = advance(scheduler, state, 'place_on_table', 1)
    state = advance(scheduler, state, 'depart')
    assert scheduler.complete(state)
    assert state.slots == (EMPTY, EMPTY) and state.gripper == EMPTY
    assert state.locations[scheduler.tag_indices[1]] == ('WS_3', 'WS_4')


def test_same_tag_cannot_be_collected_twice_from_same_area_without_delivery():
    plan = Plan('same_cube', (
        Visit('a', 'WS_1', (Step('p1', 'pick', tag_id=1),)),
        Visit('b', 'WS_1', (Step('p2', 'pick', tag_id=1),)),
        Visit('c', 'WS_3', (Step('d1', 'place_on_table', tag_id=1),)),
        Visit('d', 'WS_4', (Step('d2', 'place_on_table', tag_id=1),)),
    ))
    scheduler = Scheduler(plan, ('left', 'right'))
    assert not scheduler.feasible(scheduler.initial_state)


def test_duplicate_tag_copies_still_require_one_delivery_each():
    plan = Plan('missing_copy_delivery', (
        Visit('a', 'WS_1', (Step('p1', 'pick', tag_id=1),)),
        Visit('b', 'WS_2', (Step('p2', 'pick', tag_id=1),)),
        Visit('c', 'WS_3', (Step('d1', 'place_on_table', tag_id=1),)),
    ))
    scheduler = Scheduler(plan, ('left', 'right'))
    assert not scheduler.feasible(scheduler.initial_state)


def test_stacked_copy_does_not_block_picking_same_tag_in_another_area():
    plan = Plan('duplicates_with_stack', (
        Visit('a', 'WS_1', (Step('collect', 'pick', tag_ids=(1, 2)),)),
        Visit('b', 'WS_3', (Step('pile', 'stack', tag_ids=(1, 2), support_tag_id=14),)),
        Visit('c', 'WS_2', (Step('p1', 'pick', tag_id=1),)),
        Visit('d', 'WS_4', (Step('d1', 'place_on_table', tag_id=1),)),
    ))
    scheduler = Scheduler(plan, ('left', 'right'))
    state = advance(scheduler, scheduler.initial_state, 'pick', 2)
    state = advance(scheduler, state, 'store')
    state = advance(scheduler, state, 'pick', 1)
    state = advance(scheduler, state, 'depart')
    state = advance(scheduler, state, 'stack', 1)
    state = advance(scheduler, state, 'retrieve', 2)
    state = advance(scheduler, state, 'stack', 2)
    state = advance(scheduler, state, 'depart')
    state = advance(scheduler, state, 'pick', 1)
    state = advance(scheduler, state, 'depart')
    state = advance(scheduler, state, 'place_on_table', 1)
    assert scheduler.complete(advance(scheduler, state, 'depart'))


def test_different_identifications_choose_different_first_pick():
    scheduler = Scheduler(mission(), ('left', 'right'))
    state = scheduler.initial_state
    assert scheduler.feasible(state)
    assert scheduler.select(state, {('tag', 2): 0}).step.tag_id == 2
    assert scheduler.select(state, {('tag', 3): 0}).step.tag_id == 3
    assert scheduler.select(state, {('tag', 99): 0}) is None


def test_last_pick_cannot_leave_later_delivery_in_gripper():
    scheduler = Scheduler(mission(), ('left', 'right'))
    state = scheduler.initial_state
    for tag in (1, 2):
        state = next(c.next_state for c in scheduler.choices(state)
                     if c.step.action == 'pick' and c.step.tag_id == tag)
        state = next(c.next_state for c in scheduler.choices(state) if c.step.action == 'store')
    assert not scheduler.feasible(state)
    assert not any(c.step.action == 'pick' for c in scheduler.viable_choices(state))


def test_later_tag_stored_and_mixed_next_visit_remains_viable():
    scheduler = Scheduler(mission(), ('left', 'right'))
    state = scheduler.initial_state
    for tag in (3, 2):
        state = advance(scheduler, state, 'pick', tag)
        state = advance(scheduler, state, 'store')
    state = advance(scheduler, state, 'pick', 1)
    state = advance(scheduler, state, 'depart')
    assert state.gripper == 1 and state.slots == (3, 2)
    choice = scheduler.select(state, {('tag', 4): 0, ('container', 'red'): 0})
    assert choice.step.action == 'place_on_table'
    state = choice.next_state
    # Identification of tag 4 can be acted upon only if completion stays feasible.
    assert scheduler.feasible(state)


def test_preflight_rejects_missing_delivery_and_excess_capacity():
    no_delivery = Plan('bad', (Visit('v', 'WS_1', (Step('p', 'pick', tag_id=1),)),))
    assert not Scheduler(no_delivery, ('left', 'right')).feasible(
        Scheduler(no_delivery, ('left', 'right')).initial_state)
    plan = mission()
    scheduler = Scheduler(plan, ())
    assert not scheduler.feasible(scheduler.initial_state)


@pytest.mark.parametrize('order', [(4, 5), (5, 4)])
def test_stack_group_uses_confirmed_top_in_either_order(order):
    plan = Plan('stack', (
        Visit('collect', 'WS_1', tuple(Step(f'p{i}', 'pick', tag_id=i) for i in order)),
        Visit('deliver', 'WS_2', (Step('pile', 'stack', support_tag_id=14, tag_ids=(4, 5)),)),
    ))
    scheduler = Scheduler(plan, ('left', 'right'))
    state = scheduler.initial_state
    state = advance(scheduler, state, 'pick', order[1])
    state = advance(scheduler, state, 'store')
    state = advance(scheduler, state, 'pick', order[0])
    state = advance(scheduler, state, 'depart')
    choice = scheduler.select(state, {('tag', 14): 0})
    assert choice.step.tag_id == order[0] and choice.step.support_tag_id == 14
    state = choice.next_state
    state = advance(scheduler, state, 'retrieve', order[1])
    choice = scheduler.select(state, {})
    assert choice.step.support_tag_id == order[0]
    state = choice.next_state
    assert scheduler.complete(advance(scheduler, state, 'depart'))
    assert plan.total_steps == 6


def test_support_cannot_be_picked_with_an_object_stacked_above_it():
    plan = Plan('dependency', (
        Visit('v', 'WS_1', (Step('p4', 'pick', tag_id=4),
                           Step('pile', 'stack', support_tag_id=14, tag_ids=(4,)),
                           Step('p14', 'pick', tag_id=14),
                           Step('put14', 'place_on_table', tag_id=14))),
    ))
    scheduler = Scheduler(plan, ('left', 'right'))
    assert scheduler.feasible(scheduler.initial_state)
    state = advance(scheduler, scheduler.initial_state, 'pick', 4)
    state = next(c.next_state for c in scheduler.choices(state) if c.step.action == 'stack')
    assert not any(c.step.action == 'pick' and c.step.tag_id == 14
                   for c in scheduler.choices(state))


def test_ranking_current_view_then_memory_then_task_id():
    scheduler = Scheduler(mission(), ('left', 'right'))
    state = scheduler.initial_state
    assert scheduler.select(state, {('tag', 1): 250, ('tag', 2): 0}).step.tag_id == 2
    assert scheduler.select(state, {('tag', 1): 250, ('tag', 2): 100}).step.tag_id == 2
    assert scheduler.select(state, {('tag', 1): 0, ('tag', 2): 0}).step.tag_id == 1


def test_empty_visit_does_not_require_unnecessary_storage():
    plan = Plan('route', (
        Visit('a', 'WS_1', (Step('p', 'pick', tag_id=1),)),
        Visit('b', 'WS_2', ()),
        Visit('c', 'WS_3', (Step('d', 'place_on_table', tag_id=1),)),
    ))
    scheduler = Scheduler(plan, ('right', 'left'))
    state = advance(scheduler, scheduler.initial_state, 'pick', 1)
    choice = scheduler.select(state, {})
    assert choice.step.action == 'depart'
    state = choice.next_state
    assert state.gripper == 1 and state.slots == (EMPTY, EMPTY)
    assert advance(scheduler, state, 'depart').gripper == 1


@pytest.mark.parametrize('empty_visits', [1, 2])
@pytest.mark.parametrize('order', [(1, 2, 3), (3, 2, 1)])
def test_full_cargo_can_cross_empty_visits_before_delivery(empty_visits, order):
    plan = Plan('transit', (
        Visit('collect', 'WS_4', tuple(Step(f'p{i}', 'pick', tag_id=i) for i in order)),
        *(Visit(f'transit{i}', 'WS_5', ()) for i in range(empty_visits)),
        Visit('deliver', 'WS_6', tuple(Step(f'd{i}', 'place_on_table', tag_id=i) for i in order)),
    ), finish=True)
    scheduler = Scheduler(plan, ('left', 'right'))
    assert scheduler.feasible(scheduler.initial_state)
    state = scheduler.initial_state
    for tag in order[:-1]:
        state = advance(scheduler, state, 'pick', tag)
        state = advance(scheduler, state, 'store')
    state = advance(scheduler, state, 'pick', order[-1])
    for _ in range(empty_visits + 1):
        choice = scheduler.select(state, {})
        assert choice.step.action == 'depart'
        state = choice.next_state
        assert state.gripper == order[-1] and state.slots == order[:-1]
    while not scheduler.complete(state):
        choice = scheduler.select(state, {})
        assert choice is not None
        state = choice.next_state
    assert state.gripper == EMPTY and state.slots == (EMPTY, EMPTY)


def test_empty_visits_do_not_allow_skipping_next_manipulation_visit():
    plan = mission()
    plan = replace(plan, visits=(plan.visits[0], Visit('transit', 'WS_4', ()), *plan.visits[1:]))
    scheduler = Scheduler(plan, ('left', 'right'))
    state = scheduler.initial_state
    for tag in (1, 2):
        state = next(c.next_state for c in scheduler.choices(state)
                     if c.step.action == 'pick' and c.step.tag_id == tag)
        state = next(c.next_state for c in scheduler.choices(state) if c.step.action == 'store')
    assert not scheduler.feasible(state)


def test_trailing_empty_visits_do_not_allow_undelivered_cargo():
    plan = Plan('missing_delivery', (
        Visit('collect', 'WS_4', (Step('p1', 'pick', tag_id=1),)),
        Visit('transit', 'WS_5', ()),
    ), finish=True)
    scheduler = Scheduler(plan, ('left', 'right'))
    assert not scheduler.feasible(scheduler.initial_state)


def test_search_checks_cancellation():
    def cancel():
        raise RuntimeError('canceled')
    scheduler = Scheduler(mission(), ('left', 'right'), cancel)
    with pytest.raises(RuntimeError, match='canceled'):
        scheduler.feasible(scheduler.initial_state)


def test_precision_delivery_ranks_reference_separately_from_same_id_object():
    plan = Plan('pp_delivery', (
        Visit('collect', 'WS_67', (Step('pick_1', 'pick', tag_id=1),
                                   Step('pick_2', 'pick', tag_id=2))),
        Visit('deliver', 'PP_67', (
            Step('place_1', 'place_on_precision_table', tag_id=1, reference_tag_id=1),
            Step('place_2', 'place_on_precision_table', tag_id=2, reference_tag_id=2))),
    ))
    scheduler = Scheduler(plan, ('left', 'right'))
    state = advance(scheduler, scheduler.initial_state, 'pick', 1)
    state = advance(scheduler, state, 'store')
    state = advance(scheduler, state, 'pick', 2)
    state = advance(scheduler, state, 'depart')
    state = advance(scheduler, state, 'store')
    assert scheduler.select(state, {}) is None
    assert scheduler.select(state, {('tag', 1): 325}) is None
    choice = scheduler.select(state, {('reference', 1): 325}, 325)
    assert (choice.step.action, choice.step.tag_id) == ('retrieve', 1)
    pick_state = scheduler.initial_state
    assert scheduler.select(pick_state, {('reference', 1): 0}) is None


def test_infeasibility_names_collected_tag_without_delivery():
    plan = Plan('missing', (Visit('source', 'SH_1', (Step('collect', 'pick', tag_ids=(1, 3)),)),
                           Visit('destination', 'WS_4', (Step('pile', 'stack', tag_ids=(1,), support_tag_id=14),))))
    scheduler = Scheduler(plan, ('left', 'right'))
    assert not scheduler.feasible(scheduler.initial_state)
    message = scheduler.infeasibility_reason(scheduler.initial_state)
    assert 'tag 3' in message and "'source' (SH_1)" in message
    assert "tarefa 'collect'" in message and 'sem nenhuma tarefa de entrega' in message


def test_infeasibility_names_capacity_and_blocked_task():
    scheduler = Scheduler(mission(), ())
    assert not scheduler.feasible(scheduler.initial_state)
    message = scheduler.infeasibility_reason(scheduler.initial_state)
    assert 'capacidade: 0 slots' in message
    assert "'ws1' (WS_1)" in message
    assert 'garra ocupada pela tag' in message
    assert "tarefa 'pick_" in message


def test_infeasibility_names_delivery_without_collection():
    scheduler = Scheduler(Plan('missing_source', (Visit('deliver', 'WS_2', (
        Step('put_8', 'place_on_table', tag_id=8),)),)), ('left', 'right'))
    assert not scheduler.feasible(scheduler.initial_state)
    message = scheduler.infeasibility_reason(scheduler.initial_state)
    assert "tarefa 'put_8'" in message
    assert 'tag 8 não está na carga' in message
    assert "'deliver' (WS_2)" in message
