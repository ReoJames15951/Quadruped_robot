import math


class PIDBalanceController:
    def __init__(self, kp_roll=0.30, kd_roll=0.05, kp_pitch=0.25, kd_pitch=0.05,
                 max_out=0.05):
        self.kp_roll = kp_roll
        self.kd_roll = kd_roll
        self.kp_pitch = kp_pitch
        self.kd_pitch = kd_pitch
        self.max_out = max_out

    def update(self, imu):
        roll = imu.get("roll", 0.0)
        pitch = imu.get("pitch", 0.0)
        roll_rate = imu.get("roll_rate", 0.0)
        pitch_rate = imu.get("pitch_rate", 0.0)
        dy = -self.kp_roll * roll - self.kd_roll * roll_rate
        dx = -self.kp_pitch * pitch - self.kd_pitch * pitch_rate
        return self._clamp(dx), self._clamp(dy)

    def _clamp(self, v):
        return max(-self.max_out, min(self.max_out, v))

    @staticmethod
    def reset():
        return 0.0