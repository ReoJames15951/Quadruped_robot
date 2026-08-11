import math

from .leg import Leg

LEGS = [
    Leg(name="front_left", lx=0.13, ly=0.06, yaw=0.0, abd_sign=1.0, flex_sign=1.0),
    Leg(name="front_right", lx=0.13, ly=-0.06, yaw=0.0, abd_sign=-1.0, flex_sign=-1.0),
    Leg(name="rear_left", lx=-0.13, ly=0.06, yaw=math.pi, abd_sign=1.0, flex_sign=1.0),
    Leg(name="rear_right", lx=-0.13, ly=-0.06, yaw=math.pi, abd_sign=-1.0, flex_sign=-1.0),
]

JOINT_ORDER = [name for leg in LEGS for name in leg.joint_names]

FOOTHOLD_LATERAL = 0.055
FOOTHOLD_FORWARD = {"front": 0.06, "rear": -0.06}
STAND_BODY_HEIGHT = 0.24

SIDE = {
    "front_left": (FOOTHOLD_FORWARD["front"], 1.0),
    "front_right": (FOOTHOLD_FORWARD["front"], -1.0),
    "rear_left": (FOOTHOLD_FORWARD["rear"], 1.0),
    "rear_right": (FOOTHOLD_FORWARD["rear"], -1.0),
}

STAND = {
    "front_left": [0.19, 0.115, -STAND_BODY_HEIGHT],
    "front_right": [0.19, -0.115, -STAND_BODY_HEIGHT],
    "rear_left": [-0.19, 0.115, -STAND_BODY_HEIGHT],
    "rear_right": [-0.19, -0.115, -STAND_BODY_HEIGHT],
}

JOINT_LIMITS = {
    "hip_abduction": (-0.7, 0.7),
    "hip_flexion": (-2.4, 2.4),
    "knee_flexion": (-2.4, 2.4),
}

BODY_MASS = 1.6
GRAVITY = 9.81


def limit_key(name):
    if name.endswith("hip_abduction"):
        return "hip_abduction"
    if name.endswith("hip_flexion"):
        return "hip_flexion"
    return "knee_flexion"


def clamp_joint(name, value):
    lo, hi = JOINT_LIMITS[limit_key(name)]
    return max(lo, min(hi, value))