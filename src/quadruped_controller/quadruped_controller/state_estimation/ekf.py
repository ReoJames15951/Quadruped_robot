import numpy as np


class PoseEstimatorEKF:
    def __init__(self, dt=0.01, q_pos=1e-4, q_vel=1e-2, r_odo=1e-3, r_att=1e-2):
        self.dt = dt
        self.x = np.zeros(9)
        self.P = np.eye(9) * 0.1
        self.Q = np.diag([q_pos, q_pos, q_pos, q_vel, q_vel, q_vel, 1e-4, 1e-4, 1e-4])
        self.R = np.diag([r_odo, r_odo, r_odo, r_att, r_att, r_att])
        self.H = np.zeros((6, 9))
        self.H[:3, :3] = np.eye(3)
        self.H[3:, 3:6] = np.eye(3)
        self.Hv = np.zeros((9, 9))
        self.Hv[0:3, 0:3] = np.eye(3)
        self.Hv[3:6, 6:9] = np.eye(3)
        self.Hv[6:9, 3:6] = np.eye(3)
        self.Rv = np.diag([r_odo, r_odo, r_odo * 10.0, r_att, r_att, r_att,
                           r_odo, r_odo, r_odo])

    def predict(self, accel_body, rpy, dt):
        self.dt = dt
        x, y, z, vx, vy, vz, roll, pitch, yaw = self.x
        R = self._rotation(rpy)
        a_world = R @ np.asarray(accel_body, dtype=float)
        F = np.eye(9)
        F[:3, 3:6] = np.eye(3) * dt
        self.x[:3] += self.x[3:6] * dt
        self.x[3:6] += a_world * dt
        self.P = F @ self.P @ F.T + self.Q
        self.x[6:9] = np.asarray(rpy, dtype=float)

    def update_leg_odometry(self, pos, rpy, vel=None):
        if vel is not None:
            z = np.concatenate([np.asarray(pos, dtype=float), np.asarray(rpy, dtype=float),
                                np.asarray(vel, dtype=float)])
            H, R = self.Hv, self.Rv
        else:
            z = np.concatenate([np.asarray(pos, dtype=float), np.asarray(rpy, dtype=float)])
            H, R = self.H, self.R
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(9) - K @ H) @ self.P

    def update_velocity(self, vel):
        H = np.zeros((3, 9))
        H[:, 3:6] = np.eye(3)
        R = np.diag([self.R.diagonal()[0]] * 3)
        z = np.asarray(vel, dtype=float)
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(9) - K @ H) @ self.P

    def estimate_com(self, h_body):
        x, y, z = self.x[:3]
        return np.array([x, y, z - h_body])

    def _rotation(self, rpy):
        roll, pitch, yaw = rpy
        cr, sr = np.cos(roll), np.sin(roll)
        cp, sp = np.cos(pitch), np.sin(pitch)
        cy, sy = np.cos(yaw), np.sin(yaw)
        Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
        Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
        Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
        return Rz @ Ry @ Rx