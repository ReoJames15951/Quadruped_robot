import numpy as np


class SlopeEstimator:
    def estimate(self, feet):
        feet = np.asarray(feet, dtype=float)
        if feet.shape[0] < 3:
            return 0.0, 0.0, 0.0
        A = np.column_stack([feet[:, 0], feet[:, 1], np.ones(feet.shape[0])])
        fit, _, _, _ = np.linalg.lstsq(A, feet[:, 2], rcond=None)
        b, c, a = fit
        residuals = A @ fit - feet[:, 2]
        rms = float(np.sqrt(np.mean(residuals ** 2)))
        pitch_ref = np.arctan(b)
        roll_ref = np.arctan(-c)
        return float(pitch_ref), float(roll_ref), rms


def tilt_feedforward(pitch_ref, roll_ref):
    return {"pitch_ref": pitch_ref, "roll_ref": roll_ref}