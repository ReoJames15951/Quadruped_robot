import math
from dataclasses import dataclass

import numpy as np

DISABLE_LEG_FK_ON_ERROR = True
MAX_LEG_REACH = 0.32


@dataclass
class Leg:
    name: str
    lx: float
    ly: float
    yaw: float
    abd_sign: float
    flex_sign: float
    L1: float = 0.16
    L2: float = 0.16

    @property
    def joint_names(self):
        return [
            f"{self.name}_hip_abduction",
            f"{self.name}_hip_flexion",
            f"{self.name}_knee_flexion",
        ]


def _rot_x(theta):
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def _rot_y(theta):
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _rz(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def to_leg_frame(leg, p_body):
    delta = np.asarray(p_body, dtype=float) - np.array([leg.lx, leg.ly, 0.0])
    return _rz(leg.yaw).T @ delta


def from_leg_frame(leg, loc):
    return np.array([leg.lx, leg.ly, 0.0]) + _rz(leg.yaw) @ np.asarray(loc, dtype=float)


def leg_ik(loc, leg):
    x, y, z = float(loc[0]), float(loc[1]), float(loc[2])
    L1, L2 = leg.L1, leg.L2
    r_plane = math.hypot(y, z)
    D = math.hypot(x, r_plane)
    cos_k2 = (D * D - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
    cos_k2 = max(-1.0, min(1.0, cos_k2))
    k2 = math.acos(cos_k2)
    alpha = math.atan2(r_plane, x)
    cos_beta = (L1 * L1 + D * D - L2 * L2) / (2.0 * L1 * D)
    cos_beta = max(-1.0, min(1.0, cos_beta))
    k1 = alpha - math.acos(cos_beta)
    q_abd = leg.abd_sign * math.atan2(y, -z)
    q_hip = leg.flex_sign * k1
    q_knee = leg.flex_sign * k2
    return np.array([q_abd, q_hip, q_knee])


def leg_fk(q, leg):
    q0, q1, q2 = float(q[0]), float(q[1]), float(q[2])
    e_x = np.array([1.0, 0.0, 0.0])
    rot_abd = _rot_x(leg.abd_sign * q0)
    rot_hip = _rot_y(leg.flex_sign * q1)
    rot_knee = _rot_y(leg.flex_sign * q2)
    d1 = rot_abd @ (rot_hip @ e_x)
    d2 = rot_abd @ (rot_knee @ (rot_hip @ e_x))
    return leg.L1 * d1 + leg.L2 * d2


def ik_foot(leg, p_body, clamp=True):
    loc = to_leg_frame(leg, p_body)
    D = np.linalg.norm(loc)
    if clamp and D > MAX_LEG_REACH - 1e-6:
        loc = loc * ((MAX_LEG_REACH - 1e-6) / D)
    return leg_ik(loc, leg)


def fk_foot(leg, q):
    return from_leg_frame(leg, leg_fk(q, leg))