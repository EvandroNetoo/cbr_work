"""Retries resume the failed motion, including after grasp, within a configured finite budget."""
from types import SimpleNamespace
import pytest
from so_arm_101_moveit_config.movimento import ExecutorDoMoveIt, FalhaDoMoveIt, MovimentoIncerto, OperacaoCancelada


def executor():
    motion = ExecutorDoMoveIt.__new__(ExecutorDoMoveIt)
    motion.no = SimpleNamespace(get_logger=lambda: SimpleNamespace(error=lambda _: None))
    motion._verificar_cancelamento = lambda: None
    motion._aguardar_retentativa = lambda: None
    events = []
    motion._publicar_recuperacao = events.append
    return motion, events


@pytest.mark.parametrize('code', [-27, -1, -4, 99999, None])
@pytest.mark.parametrize("limit", [1, 2, 3])
def test_retry_same_motion_after_terminal_failure(code, limit):
    motion, events = executor()
    calls = []
    def attempt(*args):
        calls.append(args)
        if len(calls) < 4:
            raise FalhaDoMoveIt('injected', code)
    motion._executar_objetivo_uma_vez = attempt
    constraints = object()
    motion._max_attempts = limit
    with pytest.raises(FalhaDoMoveIt):
        motion.executar_objetivo('arm', constraints)
    assert len(calls) == limit
    assert all(args == calls[0] for args in calls)
    assert events == [] if limit == 1 else events[-1] == '' and len(events) == limit


def test_persistent_error_is_cancelable_and_clears_face():
    motion, events = executor()
    attempts = []
    def fail(*args):
        attempts.append(args)
        raise FalhaDoMoveIt('invalid goal', -27)
    def cancel():
        raise OperacaoCancelada('operator canceled')
    motion._executar_objetivo_uma_vez = fail
    motion._aguardar_retentativa = cancel
    with pytest.raises(OperacaoCancelada):
        motion.executar_objetivo('arm', [])
    assert len(attempts) == 1
    assert events[-1] == ''


def test_known_pregrasp_failure_still_allows_base_repositioning():
    motion, events = executor()
    motion._recuperacao_por_reposicionamento = lambda: True
    def fail(*args):
        raise FalhaDoMoveIt('unreachable', 99999)
    motion._executar_objetivo_uma_vez = fail
    with pytest.raises(FalhaDoMoveIt):
        motion.executar_objetivo('arm', [])
    assert events == []


def test_unexpected_error_is_retried():
    motion, events = executor()
    calls = []
    def attempt(*args):
        calls.append(args)
        if len(calls) == 1:
            raise RuntimeError('unknown failure')
    motion._executar_objetivo_uma_vez = attempt
    motion.executar_objetivo('arm', [])
    assert len(calls) == 2 and events[-1] == ''


def test_pending_goal_is_reconciled_before_any_resend():
    motion, events = executor()
    order = []
    motion._envio_movimento_pendente = object()
    handle = SimpleNamespace(accepted=True, get_result_async=lambda: 'result_future')
    def wait(future):
        order.append(future)
        return handle if future is motion._envio_movimento_pendente else object()
    motion._aguardar_futuro = wait
    motion._definir_objetivo_ativo = lambda h: order.append(h)
    motion._executar_objetivo_uma_vez = lambda *args: order.append('new_goal')
    motion.executar_objetivo('arm', [])
    assert order[-2:] == [None, 'new_goal']
    assert motion._envio_movimento_pendente is None


def test_missing_motion_result_is_never_replayed():
    motion, events = executor()
    calls = []
    canceled = []
    motion.cancelar_objetivo_ativo = lambda: canceled.append(True)
    def timeout(*args):
        calls.append(args)
        raise TimeoutError('no terminal result')
    motion._executar_objetivo_uma_vez = timeout
    with pytest.raises(MovimentoIncerto):
        motion.executar_objetivo('arm', [])
    assert len(calls) == 1 and canceled == [True]


def test_configured_motion_budget_allows_success_on_last_attempt():
    motion, _ = executor()
    motion._max_attempts = 3
    calls = []
    def attempt(*args):
        calls.append(True)
        if len(calls) < 3:
            raise FalhaDoMoveIt('temporary', -1)
    motion._executar_objetivo_uma_vez = attempt
    motion.executar_objetivo('arm', [])
    assert len(calls) == 3


@pytest.mark.parametrize('owns_node', [False, True])
def test_future_without_response_has_default_timeout(monkeypatch, owns_node):
    from concurrent.futures import Future
    from so_arm_101_moveit_config import movimento
    motion, _ = executor()
    motion._possui_no = owns_node
    motion._action_timeout_s = 0.1
    clock = [0.0]
    class Completion:
        def set(self): pass
        def wait(self, duration): clock[0] += duration
    monkeypatch.setattr(movimento.threading, 'Event', Completion)
    monkeypatch.setattr(movimento.time, 'monotonic', lambda: clock[0])
    monkeypatch.setattr(movimento.rclpy, 'spin_once',
                        lambda node, timeout_sec: Completion().wait(timeout_sec))
    with pytest.raises(TimeoutError):
        motion._aguardar_futuro(Future())
    assert clock[0] == 0.1
