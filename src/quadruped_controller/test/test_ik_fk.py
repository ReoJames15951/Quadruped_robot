import numpy as np
import pytest

from quadruped_controller.kinematics import LEGS, ik_foot, fk_foot

STAND = {
    "front_left": [0.19, 0.115, -0.24],
    "front_right": [0.19, -0.115, -0.24],
    "rear_left": [-0.19, 0.115, -0.24],
    "rear_right": [-0.19, -0.115, -0.24],
}


def test_stand_pose_round_trip():
    for leg in LEGS:
        target = np.array(STAND[leg.name])
        q = ik_foot(leg, target)
        reconstructed = fk_foot(leg, q)
        assert np.linalg.norm(reconstructed - target) < 1e-9


def test_reachable_workspace_round_trip():
    rng = np.random.default_rng(0)
    for leg in LEGS:
        for _ in range(200):
            loc = rng.uniform(-0.1, 0.15), rng.uniform(-0.12, 0.12), rng.uniform(-0.31, -0.15)
            D = np.linalg.norm(loc)
            if D > 0.315:
                continue
            p = np.array([leg.lx, leg.ly, 0.0]) + np.array(loc)
            q = ik_foot(leg, p)
            rec = fk_foot(leg, q)
            assert np.linalg.norm(rec - p) < 1e-6


def test_foot_on_correct_side_of_body():
    for leg in LEGS:
        q = ik_foot(leg, np.array(STAND[leg.name]))
        p = fk_foot(leg, q)
        assert p[2] == pytest.approx(-0.24, abs=1e-9)
        if leg.name.endswith("left"):
            assert p[1] > 0
        else:
            assert p[1] < 0


def test_out_of_workspace_is_clamped():
    for leg in LEGS:
        far = [0.0, 0.0, -0.6]
        q = ik_foot(leg, far)
        p = fk_foot(leg, q)
        assert np.linalg.norm(p - np.array([leg.lx, leg.ly, 0.0])) <= 0.32 + 1e-6