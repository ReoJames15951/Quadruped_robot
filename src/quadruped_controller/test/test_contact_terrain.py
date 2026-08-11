import numpy as np

from quadruped_controller.contact import ContactEstimator, SwingGate
from quadruped_controller.terrain import SlopeEstimator


def test_contact_detected_from_force_and_height():
    est = ContactEstimator(f_threshold=6.0, h_threshold=0.02)
    for _ in range(10):
        c, _ = est.update([8.0, 8.0, 8.0, 8.0], [0.001] * 4)
    assert c.all()


def test_contact_lost_when_airborne():
    est = ContactEstimator(f_threshold=6.0, h_threshold=0.02)
    for _ in range(5):
        est.update([8.0] * 4, [0.001] * 4)
    for _ in range(30):
        c, _ = est.update([1.0] * 4, [0.05] * 4)
    assert not c.any()


def test_swing_gate_requires_contact():
    gate = SwingGate(timeout=0.6)
    swing, _ = gate.update(0, 0.0, desired_swing=True, contact=False)
    assert not swing
    swing, _ = gate.update(0, 0.1, desired_swing=True, contact=True)
    assert swing


def test_swing_gate_timeout_forces_swing():
    gate = SwingGate(timeout=0.5)
    for t in (0.0, 0.2, 0.4, 0.6):
        swing, _ = gate.update(0, t, desired_swing=True, contact=False)
        assert swing == (t >= 0.5)


def test_swing_gate_releases():
    gate = SwingGate(timeout=0.5)
    gate.update(0, 0.0, desired_swing=True, contact=True)
    swing, _ = gate.update(0, 0.3, desired_swing=False, contact=True)
    assert not swing


def test_slope_estimator_recovers_forward_tilt():
    est = SlopeEstimator()
    feet = np.array([
        [0.19, 0.115, 0.0],
        [-0.19, 0.115, -0.0],
        [0.19, -0.115, 0.0],
        [-0.19, -0.115, 0.0],
    ])
    slope = 0.05
    feet[:, 2] += slope * feet[:, 0]
    pitch_ref, roll_ref, rms = est.estimate(feet)
    assert abs(pitch_ref - np.arctan(slope)) < 1e-6
    assert abs(roll_ref) < 1e-6
    assert rms < 1e-6


def test_slope_estimator_recovers_lateral_tilt():
    est = SlopeEstimator()
    feet = np.array([
        [0.19, 0.115, 0.0],
        [-0.19, 0.115, 0.0],
        [0.19, -0.115, 0.0],
        [-0.19, -0.115, 0.0],
    ])
    slope = -0.03
    feet[:, 2] += slope * feet[:, 1]
    pitch_ref, roll_ref, rms = est.estimate(feet)
    assert abs(pitch_ref) < 1e-6
    assert abs(roll_ref - np.arctan(-slope)) < 1e-6