"""Straight base travel measured in odometry, without wall following."""
from __future__ import annotations

import math

from .errors import MotionFailed


def run_base_linear(distance_m, *, max_speed_m_s=0.05, pose, publish, clock, wait, check_active):
    """Positive distance is forward along the base's initial X axis."""
    if distance_m == 0.0:
        return
    if not math.isfinite(max_speed_m_s) or max_speed_m_s <= 0.0:
        raise ValueError('max_speed_m_s deve ser positivo e finito.')
    try:
        check_active()
        x0, y0, yaw0 = pose()
        c, s = math.cos(yaw0), math.sin(yaw0)
        started = clock()
        timeout = max(10.0, abs(distance_m) / (max_speed_m_s * 0.5) * 3.0)
        while True:
            check_active()
            x, y, yaw = pose()
            along = (x - x0) * c + (y - y0) * s
            lateral = -(x - x0) * s + (y - y0) * c
            angle = math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0))
            if abs(lateral) > 0.015 or abs(angle) > 0.10:
                raise MotionFailed('Movimento reto da SH interrompido por desvio da base.')
            remaining = abs(distance_m) - math.copysign(1.0, distance_m) * along
            if remaining <= min(0.001, abs(distance_m) * 0.05):
                break
            if clock() - started >= timeout:
                raise MotionFailed('Tempo excedido no movimento reto da SH.')
            speed = math.copysign(min(max_speed_m_s, max(0.01, remaining)), distance_m)
            publish(speed, 0.0, 0.0)
            wait(1.0 / 30.0)
    finally:
        publish(0.0, 0.0, 0.0)
