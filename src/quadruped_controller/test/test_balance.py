import numpy as np

from quadruped_controller.balance import PIDBalanceController, DCMBalanceController


def test_pid_zero_at_zero_error():
    ctrl = PIDBalanceController()
    dx, dy = ctrl.update({"roll": 0.0, "pitch": 0.0, "roll_rate": 0.0, "pitch_rate": 0.0})
    assert abs(dx) < 1e-12
    assert abs(dy) < 1e-12


def test_pid_counteracts_tilt():
    ctrl = PIDBalanceController()
    dy = ctrl.update({"roll": 0.1, "pitch": 0.0, "roll_rate": 0.0, "pitch_rate": 0.0})[1]
    assert dy < 0.0


def test_pid_output_bounded():
    ctrl = PIDBalanceController()
    for roll in np.linspace(-1.0, 1.0, 20):
        dx, dy = ctrl.update({"roll": roll, "pitch": roll, "roll_rate": 0.0, "pitch_rate": 0.0})
        assert ctrl.max_out >= abs(dx)
        assert ctrl.max_out >= abs(dy)


def test_mpc_zero_control_at_equilibrium():
    ctrl = DCMBalanceController()
    dx, dy = ctrl.update({"x": 0.0, "x_dot": 0.0, "y": 0.0, "y_dot": 0.0,
                          "vx_cmd": 0.0, "vy_cmd": 0.0})
    assert abs(dx) < 1e-9
    assert abs(dy) < 1e-9


def test_mpc_rejects_disturbance_toward_reference():
    ctrl = DCMBalanceController()
    dx_back = ctrl.solve(-0.05)
    dx_front = ctrl.solve(0.05)
    assert dx_back < 0.0
    assert dx_front > 0.0


def test_mpc_closed_loop_converges():
    omega, dt = 3.5, 0.01
    ctrl = DCMBalanceController(omega=omega, dt=dt)
    x, v = 0.08, -0.05
    x_cop = 0.0
    for _ in range(400):
        zeta = x + v / omega
        dx = ctrl.solve(zeta)
        x_cop = clamp(x_cop + 0.5 * dx, -0.3, 0.3)
        accel = omega ** 2 * (x - x_cop)
        v += accel * dt
        x += v * dt
        zeta = x + v / omega
    assert abs(x) < 0.02


def test_mpc_control_bounded():
    ctrl = DCMBalanceController()
    for zeta in (0.3, -0.3, 1.0, -1.0):
        u = ctrl.solve(zeta)
        assert abs(u) <= ctrl.max_u + 1e-9


def clamp(v, lo, hi):
    return max(lo, min(hi, v))