import numpy as np

from quadruped_controller.balance import DCMBalanceController, GRFDistributor

STANCE = np.array([
    [0.19, 0.115],
    [0.19, -0.115],
    [-0.19, 0.115],
    [-0.19, -0.115],
])
MASS, G = 1.6, 9.81


def test_equal_forces_at_centered_cop():
    dist = GRFDistributor(mass=MASS, g=G)
    result = dist.solve(STANCE, cop=(0.0, 0.0))
    assert result.feasible
    assert np.allclose(result.forces[:, 2], MASS * G / 4.0, atol=0.01)
    assert np.allclose(np.array(result.cop_achieved), [0.0, 0.0], atol=0.01)


def test_forces_shift_with_cop_offset():
    dist = GRFDistributor(mass=MASS, g=G)
    result = dist.solve(STANCE, cop=(0.1, 0.0))
    assert result.feasible
    front = result.forces[0, 2] + result.forces[1, 2]
    back = result.forces[2, 2] + result.forces[3, 2]
    assert front > back


def test_total_force_matches_weight():
    dist = GRFDistributor(mass=MASS, g=G)
    for cop in [(0.0, 0.0), (0.08, -0.05), (-0.06, 0.07)]:
        result = dist.solve(STANCE, cop=cop)
        assert abs(result.forces[:, 2].sum() - MASS * G) < 1e-6


def test_friction_cone_respected():
    dist = GRFDistributor(mass=MASS, g=G, mu=0.5)
    result = dist.solve(STANCE, cop=(0.1, 0.1), accel=(3.0, -2.0))
    for fx, fy, fz in result.forces:
        assert abs(fx) <= dist.mu * fz + 1e-9
        assert abs(fy) <= dist.mu * fz + 1e-9
        assert fz >= 0.0 and fz <= dist.fz_max + 1e-9


def test_infeasible_cop_flagged():
    dist = GRFDistributor(mass=MASS, g=G)
    result = dist.solve(np.array([[0.0, 0.0]]), cop=(0.3, 0.0))
    assert not result.feasible


def test_grf_uses_dcm_reference():
    dcm = DCMBalanceController()
    ux = dcm.solve(0.06)
    uy = dcm.solve(-0.04)
    dist = GRFDistributor(mass=MASS, g=G)
    result = dist.solve(STANCE, cop=(ux, uy))
    assert result.feasible
    front = result.forces[0, 2] + result.forces[1, 2]
    back = result.forces[2, 2] + result.forces[3, 2]
    assert (front - back) * ux > 0.0