import numpy as np


class ContactEstimator:
    def __init__(self, f_threshold=6.0, h_threshold=0.02, hysteresis=1.5):
        self.f_threshold = f_threshold
        self.h_threshold = h_threshold
        self.hysteresis = hysteresis
        self._state = None
        self._smooth = None

    def update(self, fz, foot_height):
        fz = np.asarray(fz, dtype=float)
        foot_height = np.asarray(foot_height, dtype=float)
        if self._state is None or self._state.shape != fz.shape:
            self._state = np.zeros(fz.shape)
            self._smooth = np.zeros(fz.shape)
        force_contact = fz > self.f_threshold
        height_contact = np.abs(foot_height) < self.h_threshold
        measured = force_contact & height_contact
        self._state = np.where(measured, 1.0,
                               np.where(self._state > 0,
                                        self._state - 1.0 / self.hysteresis, 0.0))
        self._smooth = 0.8 * self._smooth + 0.2 * self._state
        return self._state > 0.0, self._smooth.copy()


class SwingGate:
    def __init__(self, timeout=0.6):
        self.timeout = timeout
        self._state = {}

    def update(self, leg_index, t, desired_swing, contact):
        s = self._state.get(leg_index, {"swinging": False, "swing_start": None})
        if desired_swing and not s["swinging"]:
            if contact:
                s["swinging"] = True
                s["swing_start"] = t
            elif s["swing_start"] is None:
                s["swing_start"] = t
            elif t - s["swing_start"] > self.timeout:
                s["swinging"] = True
                s["swing_start"] = t
        elif not desired_swing and s["swinging"]:
            s["swinging"] = False
            s["swing_start"] = None
        elif not desired_swing:
            s["swing_start"] = None
        self._state[leg_index] = s
        return s["swinging"], contact