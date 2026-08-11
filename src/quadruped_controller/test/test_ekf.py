import numpy as np

from quadruped_controller.state_estimation import PoseEstimatorEKF


def _run_constant_velocity(num_steps, v, dt=0.01, noise=0.01, seed=0):
    rng = np.random.default_rng(seed)
    ekf = PoseEstimatorEKF(dt=dt)
    gt_pos = np.zeros(3)
    for _ in range(num_steps):
        accel_body = np.zeros(3)
        rpy = np.zeros(3)
        ekf.predict(accel_body, rpy, dt)
        gt_pos += np.asarray(v) * dt
        measure = gt_pos + rng.normal(0, noise, 3)
        v_odo = np.asarray(v) + rng.normal(0, 0.02, 3)
        ekf.update_leg_odometry(measure, rpy, vel=v_odo)
    return np.asarray(v), ekf


def test_constant_velocity_tracked():
    steps = 500
    v, ekf = _run_constant_velocity(steps, v=[0.3, 0.1, 0.0])
    last = ekf.x[:3]
    expected = np.asarray(v) * steps * 0.01
    assert np.linalg.norm(last - expected) < 0.05
    assert np.linalg.norm(ekf.x[3:6] - v) < 0.05


def test_zero_velocity_state_converges():
    steps = 300
    rng = np.random.default_rng(1)
    ekf = PoseEstimatorEKF(dt=0.01)
    for _ in range(steps):
        ekf.predict(np.zeros(3), np.zeros(3), 0.01)
        ekf.update_leg_odometry(rng.normal(0, 0.005, 3), np.zeros(3))
    assert np.linalg.norm(ekf.x[:3]) < 0.03
    assert np.linalg.norm(ekf.x[3:6]) < 0.03


def test_acceleration_profile_tracked():
    dt = 0.01
    ekf = PoseEstimatorEKF(dt=dt)
    rng = np.random.default_rng(2)
    gt_pos, gt_vel = np.zeros(3), np.zeros(3)
    for step in range(400):
        a_world = np.array([1.0, 0.0, 0.0]) if step < 150 else np.zeros(3)
        accel_body = a_world
        ekf.predict(accel_body, np.zeros(3), dt)
        gt_vel = gt_vel + a_world * dt
        gt_pos = gt_pos + gt_vel * dt
        if step % 5 == 0:
            v_odo = gt_vel + rng.normal(0, 0.02, 3)
            ekf.update_leg_odometry(gt_pos + rng.normal(0, 0.01, 3), np.zeros(3),
                                    vel=v_odo)
    assert np.linalg.norm(ekf.x[:3] - gt_pos) < 0.08
    assert np.linalg.norm(ekf.x[3:6] - gt_vel) < 0.06