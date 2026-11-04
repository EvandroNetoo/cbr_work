"""Retries resume the failed motion, including after grasp, until canceled."""
from types import SimpleNamespace
import pytest
from so_arm_101_moveit_config.movimento import ExecutorDoMoveIt, FalhaDoMoveIt, OperacaoCancelada


def executor():
    motion = ExecutorDoMoveIt.__new__(ExecutorDoMoveIt)
    motion.no = SimpleNamespace(get_logger=lambda: SimpleNamespace(error=lambda _: None))
    motion._verificar_cancelamento = lambda: None
    motion._aguardar_retentativa = lambda: None
    events = []
    motion._publicar_recuperacao = events.append
    return motion, events


@pytest.mark.parametrize('code', [-27, -1, -4, 99999, None])
def test_retry_same_motion_after_terminal_failure(code):
    motion, events = executor()
    calls = []
    def attempt(*args):
        calls.append(args)
        if len(calls) < 4:
            raise FalhaDoMoveIt('injected', code)
    motion._executar_objetivo_uma_vez = attempt
    constraints = object()
    motion.executar_objetivo('arm', constraints)
    assert len(calls) == 4
    assert all(args == calls[0] for args in calls)
    assert events[-1] == '' and len(events) == 4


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
