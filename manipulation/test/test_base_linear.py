import math

import pytest

from manipulation.base_linear import run_base_linear
from manipulation.errors import MotionFailed


@pytest.mark.parametrize('distance', [-0.12, 0.0, 0.12])
@pytest.mark.parametrize('max_speed', [0.005, 0.025, 0.08])
def test_linear_travel_uses_initial_heading_and_stops(distance, max_speed):
    state = {'time': 0.0, 'along': 0.0, 'vx': 0.0}
    commands = []

    def publish(vx, vy, wz):
        commands.append((vx, vy, wz))
        state['vx'] = vx

    def wait(dt):
        state['time'] += dt
        state['along'] += state['vx'] * dt

    # Base facing world Y; travel must still use base X commands.
    run_base_linear(distance, max_speed_m_s=max_speed,
                    pose=lambda: (1.0, 2.0 + state['along'], math.pi / 2),
                    publish=publish, clock=lambda: state['time'], wait=wait,
                    check_active=lambda: None)
    assert state['along'] == pytest.approx(distance, abs=0.001)
    assert all(vy == wz == 0.0 for _, vy, wz in commands)
    if distance:
        assert commands[-1] == (0.0, 0.0, 0.0)
        assert all(vx * distance >= 0.0 for vx, _, _ in commands)
        assert max(abs(vx) for vx, _, _ in commands) == pytest.approx(max_speed)
    else:
        assert commands == []


@pytest.mark.parametrize('failure', ['timeout', 'odometry', 'cancel', 'drift'])
def test_linear_travel_stops_on_failure(failure):
    state = {'time': 0.0}
    commands = []

    def pose():
        if state['time'] > 0:
            if failure == 'odometry':
                raise MotionFailed('odom')
            if failure == 'drift':
                return (0.0, 0.02, 0.0)
        return (0.0, 0.0, 0.0)

    def check():
        if state['time'] > 0 and failure == 'cancel':
            raise RuntimeError('cancel')

    def wait(dt):
        state['time'] += dt

    with pytest.raises((MotionFailed, RuntimeError)):
        run_base_linear(0.1, pose=pose, publish=lambda *cmd: commands.append(cmd),
                        clock=lambda: state['time'], wait=wait, check_active=check)
    assert commands[0][0] > 0
    assert commands[-1] == (0.0, 0.0, 0.0)
