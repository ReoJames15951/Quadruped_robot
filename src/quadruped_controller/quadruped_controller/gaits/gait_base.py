import math

import numpy as np


class GaitController:
    def __init__(self, period, duty, phase_offsets, name):
        self.period = period
        self.duty = duty
        self.phase_offsets = np.asarray(phase_offsets, dtype=float)
        self.name = name

    def phase(self, leg_index, t):
        return ((t / self.period) + self.phase_offsets[leg_index]) % 1.0

    def stance_velocity(self, vx, vy, wz, leg):
        return np.array([-vx + wz * leg.ly, -vy - wz * leg.lx])

    def swing_velocity(self, stance_vel, leg):
        return -stance_vel * (self.duty / (1.0 - self.duty))

    def trajectory(self, t, foothold, stance_vel, leg_index):
        fh = np.asarray(foothold, dtype=float)
        sv = np.asarray(stance_vel, dtype=float)
        if fh.size < 2:
            raise ValueError("foothold must have x,y")
        fh = fh[:2].copy()
        if sv.size > 2:
            sv = sv[:2]
        ph = self.phase(leg_index, t)
        stroke = sv * self.duty * self.period
        if ph < self.duty:
            u = ph / self.duty
            stance = True
            xy = fh + stroke * (u - 0.5)
        else:
            u = (ph - self.duty) / (1.0 - self.duty)
            stance = False
            xy = fh + stroke * (0.5 - u)
        return xy, stance, u

    @staticmethod
    def swing_height(step_height, u):
        return step_height * math.sin(math.pi * u)


def trot_gait(period):
    return GaitController(
        period=period,
        duty=0.5,
        phase_offsets=[0.0, 0.5, 0.5, 0.0],
        name="trot",
    )


def crawl_gait(period):
    return GaitController(
        period=period,
        duty=0.75,
        phase_offsets=[0.0, 0.25, 0.5, 0.75],
        name="crawl",
    )