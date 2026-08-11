import math

from .leg import Leg, ik_foot, fk_foot, to_leg_frame, from_leg_frame, leg_ik, leg_fk

LEGS = [
    Leg(name="front_left", lx=0.13, ly=0.06, yaw=0.0, abd_sign=1.0, flex_sign=1.0),
    Leg(name="front_right", lx=0.13, ly=-0.06, yaw=0.0, abd_sign=-1.0, flex_sign=-1.0),
    Leg(name="rear_left", lx=-0.13, ly=0.06, yaw=math.pi, abd_sign=1.0, flex_sign=1.0),
    Leg(name="rear_right", lx=-0.13, ly=-0.06, yaw=math.pi, abd_sign=-1.0, flex_sign=-1.0),
]

JOINT_ORDER = [name for leg in LEGS for name in leg.joint_names]