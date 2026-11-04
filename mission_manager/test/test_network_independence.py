"""Remote observability must not own the mission execution lifetime."""
import json
import threading
from types import SimpleNamespace

from std_srvs.srv import Trigger
from mission_manager.models import Step
from mission_manager.node import MissionManager


def test_status_after_client_disconnect_keeps_last_uuid_and_plan():
    manager = MissionManager.__new__(MissionManager)
    manager._lock = threading.RLock()
    manager._mission_goal_handle = None
    manager._last_goal_id = '01' * 16
    manager._last_plan_id = 'example'
    manager._status = 'succeeded'
    manager._busy = False
    manager._current_step_index = 3
    manager._completed_steps = 3
    response = manager._get_status(Trigger.Request(), Trigger.Response())
    state = json.loads(response.message)
    assert response.success and state['goal_id'] == '01' * 16
    assert state['status'] == 'succeeded' and state['plan_id'] == 'example'
    assert not manager._busy


def test_feedback_transport_error_does_not_request_cancel():
    manager = MissionManager.__new__(MissionManager)
    manager._cancel_event = threading.Event()
    warnings = []
    manager.get_logger = lambda: SimpleNamespace(warning=warnings.append)
    def disconnected(feedback):
        raise RuntimeError('external reader disconnected')
    handle = SimpleNamespace(publish_feedback=disconnected)
    manager._feedback(handle, 0, 1, Step('step', 'navigate'), 'running')
    assert warnings and not manager._cancel_event.is_set()
