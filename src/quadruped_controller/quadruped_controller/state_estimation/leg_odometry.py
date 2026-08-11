import numpy as np

from quadruped_controller.kinematics import LEGS, leg_fk


def numeric_jacobian(leg, q, eps=1e-7):
    q = np.asarray(q, dtype=float)
    J = np.zeros((3, 3))
    for i in range(3):
        qp = q.copy()
        qm = q.copy()
        qp[i] += eps
        qm[i] -= eps
        J[:, i] = (leg_fk(qp, leg) - leg_fk(qm, leg)) / (2.0 * eps)
    return J


def body_velocity_from_legs(qs, qds, stance_active):
    v = np.zeros(3)
    n = 0
    for leg_index, active in enumerate(stance_active):
        if not active:
            continue
        leg = LEGS[leg_index]
        names = leg.joint_names
        q = np.array([qs[name] for name in names])
        qd = np.array([qds[name] for name in names])
        jac = numeric_jacobian(leg, q)
        v -= jac @ qd
        n += 1
    return v / (n if n else 1.0), n