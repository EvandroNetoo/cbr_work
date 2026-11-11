from concurrent.futures import Future
from types import SimpleNamespace
import threading
import pytest
from mission_manager.node import MissionManager
from mission_manager.world_state import WorldState
from mission_manager.errors import MissionCanceled, StepFailed
from mission_manager import node as node_module
from mission_manager import resilience


def manager():
    m = MissionManager.__new__(MissionManager)
    m._retry_unknown_errors = True
    m._world_state = WorldState(['left', 'right'])
    m._check_canceled = lambda: None
    m.get_logger = lambda: SimpleNamespace(error=lambda _: None, warning=lambda _: None)
    messages = []
    m._operation_recovery_publisher = SimpleNamespace(publish=lambda msg: messages.append(msg.data))
    return m, messages


@pytest.mark.parametrize('limit', [1, 2, 3])
def test_unexpected_error_consumes_operation_budget(limit):
    m, messages = manager()
    m._operation_max_attempts = limit
    calls = []
    def operation():
        calls.append(True)
        raise RuntimeError('persistent unknown error')
    error = m._retry_operation(operation, 'pick')
    assert isinstance(error, RuntimeError)
    assert len(calls) == limit


def test_unknown_inventory_is_never_replayed():
    m, messages = manager()
    def operation():
        m._world_state.mark_unknown()
        raise RuntimeError('physical effect not confirmed')
    with pytest.raises(StepFailed, match='estado físico não confirmado'):
        m._retry_operation(operation, 'pick')
    assert messages == []


def test_confirmed_transfer_is_not_replayed_after_unexpected_error():
    m, messages = manager()
    calls = []
    def operation():
        calls.append(True)
        m._world_state.commit_pick(7)
        raise RuntimeError('failed after confirmed grasp')
    expected = SimpleNamespace(gripper=7, slots=(-1, -1))
    assert m._retry_operation(operation, 'pick', expected=expected) is None
    assert calls == [True] and messages == []


def test_recovery_does_not_suspend_timeout_and_remains_cancelable(monkeypatch):
    m, _ = manager()
    m._motion_recovering = threading.Event()
    m._motion_recovering.set()
    clock = [0.0]
    f = Future()
    class Completion:
        def set(self): pass
        def wait(self, duration):
            clock[0] += 0.25
            if clock[0] >= 3.0:
                f.set_result('success')
    monkeypatch.setattr(node_module.threading, 'Event', Completion)
    monkeypatch.setattr(node_module.time, 'monotonic', lambda: clock[0])
    with pytest.raises(TimeoutError):
        m._wait_future(f, 0.5)
    assert clock[0] == 0.5
    def cancel(): raise MissionCanceled('canceled')
    m._check_canceled = cancel
    with pytest.raises(MissionCanceled):
        m._wait_future(Future(), 0.5)
