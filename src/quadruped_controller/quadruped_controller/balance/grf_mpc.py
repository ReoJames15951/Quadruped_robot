import numpy as np


def _project_affine(f, A, b):
    res = A @ f - b
    step = A.T @ np.linalg.pinv(A @ A.T, rcond=1e-8) @ res
    return f - step


class GRFDistributor:
    def __init__(self, mass=1.6, g=9.81, mu=0.8, fz_max=60.0, iters=200,
                 tol=1e-10, relaxation=0.95):
        self.mass = mass
        self.g = g
        self.mu = mu
        self.fz_max = fz_max
        self.iters = iters
        self.tol = tol
        self.relaxation = relaxation
        self._W = mass * g
        self._fz_nom = self._W / 4.0

    def solve(self, feet_xy, cop=(0.0, 0.0), accel=(0.0, 0.0)):
        feet_xy = np.asarray(feet_xy, dtype=float)
        n = feet_xy.shape[0]
        cop = np.asarray(cop, dtype=float)
        accel = np.asarray(accel, dtype=float)

        A = np.vstack([np.ones(n), feet_xy[:, 0] - cop[0], feet_xy[:, 1] - cop[1]])
        b = np.array([self._W, 0.0, 0.0])
        f_lower = np.zeros(n)
        f_upper = np.full(n, self.fz_max)

        f = np.full(n, self._fz_nom)
        if n == 0:
            return self._result(np.zeros(n), feet_xy, cop, accel, False, 0.0)
        f = np.clip(f, f_lower, f_upper)
        for _ in range(self.iters):
            f = self.relaxation * _project_affine(f, A, b) + (1.0 - self.relaxation) * f
            f = np.clip(f, f_lower, f_upper)
            constraints = np.max(np.abs(A @ f - b))
            if constraints < self.tol:
                break
        feasible = constraints < self.tol
        return self._result(f, feet_xy, cop, accel, feasible, float(constraints))

    def _result(self, fz, feet_xy, cop, accel, feasible, residual):
        n = feet_xy.shape[0]
        fz = np.clip(fz, 0.0, self.fz_max)
        if fz.sum() > 0:
            fx = self.mass * accel[0] * fz / fz.sum()
            fy = self.mass * accel[1] * fz / fz.sum()
        else:
            fx = np.zeros(n)
            fy = np.zeros(n)
        fx = np.clip(fx, -self.mu * fz, self.mu * fz)
        fy = np.clip(fy, -self.mu * fz, self.mu * fz)
        forces = np.stack([fx, fy, fz], axis=1)
        cop_achieved = [0.0, 0.0]
        if fz.sum() > 0:
            cop_achieved = [float((feet_xy[:, 0] * fz).sum() / fz.sum()),
                            float((feet_xy[:, 1] * fz).sum() / fz.sum())]
        return _GRFResult(forces, cop_achieved, cop, feasible, residual)


class _GRFResult:
    def __init__(self, forces, cop_achieved, cop_target, feasible, residual):
        self.forces = forces
        self.cop_achieved = cop_achieved
        self.cop_target = cop_target
        self.feasible = feasible
        self.residual = residual