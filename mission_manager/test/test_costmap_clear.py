"""Mission startup clears both Nav2 costmaps without blocking on failures."""
from concurrent.futures import Future
from types import SimpleNamespace
import threading

import pytest
from nav2_msgs.srv import ClearEntireCostmap

from mission_manager.errors import MissionCanceled
from mission_manager.node import MissionManager


@pytest.mark.parametrize('failure', [None, 'unavailable', 'exception', 'timeout', 'no_response'])
def test_both_costmaps_are_attempted_even_if_first_fails(failure):
    manager = MissionManager.__new__(MissionManager)
    manager._cancel_event = threading.Event()
    manager._server_timeout = lambda: 0.01
    logs, calls = [], []
    manager.get_logger = lambda: SimpleNamespace(info=logs.append, warning=logs.append)
    futures = []

    def client(name, fail=None):
        def call(request):
            assert isinstance(request, ClearEntireCostmap.Request)
            calls.append(name)
            future = Future()
            futures.append(future)
            if fail == 'exception':
                future.set_exception(RuntimeError('failed'))
            elif fail != 'timeout':
                future.set_result(None if fail == 'no_response' else ClearEntireCostmap.Response())
            return future
        return SimpleNamespace(srv_name=name, wait_for_service=lambda **_: fail != 'unavailable',
                               call_async=call)

    manager._clear_costmap_clients = [client('local', failure), client('global')]
    manager._clear_navigation_costmaps()
    assert calls == (['global'] if failure == 'unavailable' else ['local', 'global'])
    assert 'Costmap limpo: global.' in logs
    assert any('A missão seguirá normalmente.' in log for log in logs) == (failure is not None)
    assert all(future.done() for future in futures)


def test_cancel_during_clear_stops_startup():
    manager = MissionManager.__new__(MissionManager)
    manager._cancel_event = threading.Event()
    manager._cancel_active_child = lambda: None
    manager._server_timeout = lambda: 1.0
    future = Future()

    def call(_request):
        manager._cancel_event.set()
        return future

    manager._clear_costmap_clients = [SimpleNamespace(
        srv_name='local', wait_for_service=lambda **_: True, call_async=call)]
    with pytest.raises(MissionCanceled):
        manager._clear_navigation_costmaps()
    assert future.cancelled()
