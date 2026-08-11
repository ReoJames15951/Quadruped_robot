import numpy as np


class DCMBalanceController:
    def __init__(self, omega=3.5, dt=0.01, horizon=8, r_u=1e-3, max_u=0.08,
                 w_terminal=20.0):
        self.omega = omega
        self.dt = dt
        self.horizon = horizon
        self.r_u = r_u
        self.max_u = max_u
        self.w_terminal = w_terminal
        self._build_matrices()

    def _build_matrices(self):
        dt, omega, N = self.dt, self.omega, self.horizon
        A = np.exp(omega * dt)
        B = -(A - 1.0)
        M = np.zeros((N, N))
        for k in range(N):
            for j in range(k):
                M[k, j] = A ** (k - 1 - j) * B
        z0 = A ** np.arange(N)
        w = np.r_[np.ones(N - 1), self.w_terminal]
        self._M = M
        self._z0 = z0
        self._W = np.diag(w)
        self._H = M.T @ self._W @ M + self.r_u * np.eye(N)
        self._H_inv = np.linalg.inv(self._H)

    def solve(self, zeta, zeta_ref=0.0):
        u = self._H_inv @ (self._M.T @ (self._W @ (zeta_ref - self._z0 * zeta)))
        return float(np.clip(u[0], -self.max_u, self.max_u))

    def update(self, imu):
        x = imu.get("x", 0.0)
        xd = imu.get("x_dot", 0.0)
        y = imu.get("y", 0.0)
        yd = imu.get("y_dot", 0.0)
        vxc = imu.get("vx_cmd", 0.0)
        vyc = imu.get("vy_cmd", 0.0)
        dx = self.solve(x + xd / self.omega, vxc / self.omega)
        dy = self.solve(y + yd / self.omega, vyc / self.omega)
        return dx, dy

    @staticmethod
    def reset():
        return 0.0