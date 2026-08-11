import numpy as np
import pytest

from quadruped_controller.safety import VelocitySaturator, CommandWatchdog, Estop


def test_velocity_saturator_clamps_linear():
    sat = VelocitySaturator(max_linear=0.5)
    vx, vy, wz = sat.apply(1.0, 0.0, 0.2)
    assert abs(vx) <= 0.5 + 1e-9
    assert abs(vy) <= 0.5 + 1e-9
    assert abs(wz) == 0.2


def test_velocity_saturator_preserves_direction():
    sat = VelocitySaturator(max_linear=0.3)
    vx, vy, _ = sat.apply(0.3, 0.4, 0.0)
    assert abs(vx - 0.3 * 0.6) < 1e-9
    assert abs(vy - 0.4 * 0.6) < 1e-9


def test_velocity_saturator_clamps_angular():
    sat = VelocitySaturator(max_angular=0.8)
    _, _, wz = sat.apply(0.0, 0.0, 3.0)
    assert wz == pytest.approx(0.8)


def test_watchdog_expires_after_timeout():
    wd = CommandWatchdog(timeout=0.5)
    wd.notify(0.0)
    assert not wd.expired(0.4)
    assert wd.expired(0.6)


def test_watchdog_freeze_before_any_command():
    wd = CommandWatchdog(timeout=0.5)
    assert wd.expired(0.0)


def test_watchdog_resumes_after_notify():
    wd = CommandWatchdog(timeout=0.5)
    wd.notify(0.0)
    assert wd.expired(1.0)
    wd.notify(1.1)
    assert not wd.expired(1.2)


def test_estop_state_machine():
    e = Estop(started=True)
    assert e.is_running()
    assert e.request_stop()
    assert not e.is_running()
    assert e.request_start()
    assert e.is_running()