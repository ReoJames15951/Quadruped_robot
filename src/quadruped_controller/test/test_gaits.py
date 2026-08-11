import numpy as np

from quadruped_controller.gaits import trot_gait, crawl_gait
from quadruped_controller.kinematics import LEGS

FOOTHOLDS = {
    "front_left": [0.06, 0.115, -0.24],
    "front_right": [0.06, -0.115, -0.24],
    "rear_left": [-0.06, 0.115, -0.24],
    "rear_right": [-0.06, -0.115, -0.24],
}


def test_stance_swing_continuity_trot():
    gait = trot_gait(0.5)
    for i, leg in enumerate(LEGS):
        fh = np.array(FOOTHOLDS[leg.name])
        stroke = np.array([-0.3, 0.0])
        boundary = ((gait.duty - gait.phase_offsets[i]) % 1.0) * gait.period
        xy_stance, stance_end, _ = gait.trajectory(boundary - 1e-12, fh, stroke, i)
        xy_swing, stance_start, _ = gait.trajectory(boundary + 1e-12, fh, stroke, i)
        assert stance_end and not stance_start
        assert np.linalg.norm(xy_stance - xy_swing) < 1e-9


def test_swing_stance_continuity_trot():
    gait = trot_gait(0.5)
    for i in range(len(LEGS)):
        fh = np.array(FOOTHOLDS["front_left"])
        stroke = np.array([0.3, 0.1])
        boundary = ((1.0 - gait.phase_offsets[i]) % 1.0) * gait.period
        xy_swing, sw, _ = gait.trajectory(boundary - 1e-12, fh, stroke, i)
        xy_stance, st, _ = gait.trajectory(boundary + 1e-12, fh, stroke, i)
        assert (not sw) and st
        assert np.linalg.norm(xy_swing - xy_stance) < 1e-9


def test_zero_velocity_foot_is_static():
    gait = trot_gait(0.5)
    fh = np.array(FOOTHOLDS["front_left"])
    prev = None
    for t in np.linspace(0.0, gait.period, 50):
        xy, _, _ = gait.trajectory(t, fh, np.array([0.0, 0.0]), 0)
        if prev is not None:
            assert np.linalg.norm(xy - prev) < 1e-12
        prev = xy


def test_crawl_has_three_foot_contact_at_all_times():
    gait = crawl_gait(0.6)
    for t in np.linspace(0.0, 2.0 * gait.period, 200):
        n_stance = 0
        for i in range(len(LEGS)):
            _, stance, _ = gait.trajectory(t, np.array([0.0, 0.0, -0.24]),
                                           np.array([0.1, 0.0]), i)
            n_stance += int(stance)
        assert n_stance == 3


def test_trot_has_two_foot_contact():
    gait = trot_gait(0.5)
    for t in np.linspace(0.0, gait.period, 200):
        n_stance = 0
        for i in range(len(LEGS)):
            _, stance, _ = gait.trajectory(t, np.array([0.0, 0.0, -0.24]),
                                           np.array([0.1, 0.0]), i)
            n_stance += int(stance)
        assert n_stance == 2 or t % gait.period < 1e-9