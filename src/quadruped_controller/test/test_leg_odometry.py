import numpy as np

from quadruped_controller.kinematics import LEGS, leg_fk
from quadruped_controller.state_estimation import PoseEstimatorEKF, numeric_jacobian, body_velocity_from_legs


def test_jacobian_matches_finite_difference():
    rng = np.random.default_rng(0)
    for leg in LEGS:
        for _ in range(20):
            q = rng.uniform([-0.5, -1.5, -1.5], [0.5, 1.5, 1.5])
            dq = rng.normal(0, 1e-4, 3)
            J = numeric_jacobian(leg, q)
            analytic = J @ dq
            finite = leg_fk(q + dq, leg) - leg_fk(q, leg)
            assert np.allclose(analytic, finite, atol=1e-6)


def test_body_velocity_zero_when_joints_still():
    qs = {"front_left_hip_flexion": 0.675, "front_left_knee_flexion": 1.314,
          "front_left_hip_abduction": 0.225,
          "front_right_hip_flexion": -0.675, "front_right_knee_flexion": -1.314,
          "front_right_hip_abduction": 0.225,
          "rear_left_hip_flexion": 0.675, "rear_left_knee_flexion": 1.314,
          "rear_left_hip_abduction": -0.225,
          "rear_right_hip_flexion": -0.675, "rear_right_knee_flexion": -1.314,
          "rear_right_hip_abduction": -0.225}
    qds = {name: 0.0 for name in qs}
    v, n = body_velocity_from_legs(qs, qds, [True] * 4)
    assert n == 4
    assert np.linalg.norm(v) < 1e-12


def test_body_velocity_opposes_foot_velocity():
    rng = np.random.default_rng(1)
    qs = {"front_left_hip_flexion": 0.675, "front_left_knee_flexion": 1.314,
          "front_left_hip_abduction": 0.225}
    qd = rng.normal(0, 0.3, 3)
    foot_vel = numeric_jacobian(LEGS[0], [qs["front_left_hip_abduction"],
                                          qs["front_left_hip_flexion"],
                                          qs["front_left_knee_flexion"]]) @ qd
    qds = {"front_left_hip_abduction": qd[0], "front_left_hip_flexion": qd[1],
           "front_left_knee_flexion": qd[2],
           "front_right_hip_abduction": 0.0, "front_right_hip_flexion": 0.0,
           "front_right_knee_flexion": 0.0,
           "rear_left_hip_abduction": 0.0, "rear_left_hip_flexion": 0.0,
           "rear_left_knee_flexion": 0.0,
           "rear_right_hip_abduction": 0.0, "rear_right_hip_flexion": 0.0,
           "rear_right_knee_flexion": 0.0}
    v, n = body_velocity_from_legs(qs, qds, [True, False, False, False])
    assert n == 1
    assert np.allclose(v, -foot_vel, atol=1e-9)


def test_ekf_velocity_only_update_tracks():
    rng = np.random.default_rng(2)
    ekf = PoseEstimatorEKF(dt=0.01)
    v_true = np.array([0.3, -0.05, 0.0])
    for _ in range(300):
        ekf.predict(np.zeros(3), np.zeros(3), 0.01)
        ekf.update_velocity(v_true + rng.normal(0, 0.01, 3))
    assert np.linalg.norm(ekf.x[3:6] - v_true) < 0.05