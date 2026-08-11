import math

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from geometry_msgs.msg import Twist, PoseArray, Pose, Point
from std_msgs.msg import Float64MultiArray, String

from quadruped_controller.kinematics import LEGS, JOINT_ORDER, ik_foot, leg_fk
from quadruped_controller.gaits import trot_gait, crawl_gait
from quadruped_controller.balance import PIDBalanceController, DCMBalanceController


def quat_to_rpy(q):
    x, y, z, w = q[0], q[1], q[2], q[3]
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


SIDE = {
    "front_left": (0.06, 1.0),
    "front_right": (0.06, -1.0),
    "rear_left": (-0.06, 1.0),
    "rear_right": (-0.06, -1.0),
}

LIMITS = {
    "hip_abduction": (-0.7, 0.7),
    "hip_flexion": (-2.4, 2.4),
    "knee_flexion": (-2.4, 2.4),
}


def clamp_joint(name, value):
    lo, hi = LIMITS[_limit_key(name)]
    return max(lo, min(hi, value))


def _limit_key(name):
    if name.endswith("hip_abduction"):
        return "hip_abduction"
    if name.endswith("hip_flexion"):
        return "hip_flexion"
    return "knee_flexion"


class QuadrupedControllerNode(Node):
    def __init__(self):
        super().__init__("quadruped_controller")

        self.declare_parameter("control_rate", 200.0)
        self.declare_parameter("stride_frequency", 1.8)
        self.declare_parameter("gait", "trot")
        self.declare_parameter("body_height", 0.24)
        self.declare_parameter("step_height", 0.075)
        self.declare_parameter("max_stroke", 0.22)
        self.declare_parameter("balance", "pid")
        self.declare_parameter("balance_kp_roll", 0.30)
        self.declare_parameter("balance_kd_roll", 0.05)
        self.declare_parameter("balance_kp_pitch", 0.25)
        self.declare_parameter("balance_kd_pitch", 0.05)
        self.declare_parameter("mpc_omega", 3.5)
        self.declare_parameter("mpc_horizon", 8)
        self.declare_parameter("soft_start_duration", 1.0)

        self.control_rate = self.get_parameter("control_rate").value
        self.stride_frequency = self.get_parameter("stride_frequency").value
        self.body_height = self.get_parameter("body_height").value
        self.step_height = self.get_parameter("step_height").value
        self.max_stroke = self.get_parameter("max_stroke").value
        gait_name = self.get_parameter("gait").value
        balance_name = self.get_parameter("balance").value

        period = 1.0 / self.stride_frequency
        self.gait = trot_gait(period) if gait_name == "trot" else crawl_gait(period)

        if balance_name == "mpc":
            self.balance = DCMBalanceController(
                omega=self.get_parameter("mpc_omega").value,
                horizon=self.get_parameter("mpc_horizon").value,
            )
        elif balance_name == "pid":
            self.balance = PIDBalanceController(
                kp_roll=self.get_parameter("balance_kp_roll").value,
                kd_roll=self.get_parameter("balance_kd_roll").value,
                kp_pitch=self.get_parameter("balance_kp_pitch").value,
                kd_pitch=self.get_parameter("balance_kd_pitch").value,
            )
        else:
            self.balance = None

        self.soft_start = self.get_parameter("soft_start_duration").value
        self._lin_vel = [0.0, 0.0]
        self._ang_vel = 0.0
        self._imu = {"roll": 0.0, "pitch": 0.0, "roll_rate": 0.0, "pitch_rate": 0.0,
                     "x": 0.0, "y": 0.0, "x_dot": 0.0, "y_dot": 0.0,
                     "vx_cmd": 0.0, "vy_cmd": 0.0}
        self._last_polygon = [0.0, 0.0]
        self._joint_states_ok = False
        self._current_pos = None
        self._ramp_start = None

        self._footholds = {}
        for leg in LEGS:
            fwd, lat = SIDE[leg.name]
            self._footholds[leg.name] = [fwd, leg.ly + lat * 0.055, -self.body_height]

        self.cmd_pub = self.create_publisher(
            Float64MultiArray, "/quadruped/joint_group_position_controller/commands", 10)
        self.foot_pub = self.create_publisher(PoseArray, "/quadruped/foot_pose", 10)
        self.gait_pub = self.create_publisher(String, "/quadruped/gait_state", 10)

        self.create_subscription(Twist, "/cmd_vel", self._cmd_cb, 5)
        self.create_subscription(Imu, "/imu/data", self._imu_cb, 5)
        self.create_subscription(JointState, "/quadruped/joint_states", self._js_cb, 5)

        self.timer = self.create_timer(1.0 / self.control_rate, self._step)

    def _cmd_cb(self, msg):
        self._lin_vel = [msg.linear.x, msg.linear.y]
        self._ang_vel = msg.angular.z

    def _imu_cb(self, msg):
        roll, pitch, yaw = quat_to_rpy(
            [msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w])
        self._imu["roll"] = roll
        self._imu["pitch"] = pitch
        self._imu["roll_rate"] = msg.angular_velocity.x
        self._imu["pitch_rate"] = msg.angular_velocity.y
        self._imu["vx_cmd"] = self._lin_vel[0]
        self._imu["vy_cmd"] = self._lin_vel[1]

    def _js_cb(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(name in pos for name in JOINT_ORDER):
            self._current_pos = [pos[name] for name in JOINT_ORDER]
            self._joint_states_ok = True

    def _step(self):
        t = self.get_clock().now().nanoseconds / 1e9
        vx, vy = self._lin_vel
        wz = self._ang_vel

        polygon = self._foot_polygon_centroid(t, vx, vy, wz)

        balance_dx, balance_dy = 0.0, 0.0
        if self.balance is not None:
            self._imu["x_dot"] = (polygon[0] - self._last_polygon[0]) * self.control_rate
            self._imu["y_dot"] = (polygon[1] - self._last_polygon[1]) * self.control_rate
            self._last_polygon = list(polygon)
            self._imu["x"] = polygon[0] - self.body_height * math.tan(self._imu["pitch"])
            self._imu["y"] = polygon[1] - self.body_height * math.tan(self._imu["roll"])
            balance_dx, balance_dy = self.balance.update(self._imu)

        targets = []
        feet = PoseArray()
        feet.header.frame_id = "base_link"
        feet.header.stamp = self.get_clock().now().to_msg()

        for i, leg in enumerate(LEGS):
            foothold = np.array(self._footholds[leg.name])
            stroke = self.gait.stance_velocity(vx, vy, wz, leg)
            stroke = np.array(stroke)
            stroke_mag = np.linalg.norm(stroke) * self.gait.period * self.gait.duty
            if stroke_mag > self.max_stroke:
                stroke = stroke * (self.max_stroke / stroke_mag)
            xy, stance, u = self.gait.trajectory(t, foothold, stroke, i)
            target = [float(xy[0]) + balance_dx, float(xy[1]) + balance_dy]
            if stance:
                target.append(-self.body_height)
            else:
                target.append(-self.body_height + self.gait.swing_height(self.step_height, u))
            targets.append(target)

            pose = Pose()
            pose.position = Point(x=target[0], y=target[1], z=target[2])
            feet.poses.append(pose)

        raw = self._solve_all(targets)
        if self._current_pos is not None:
            if self._ramp_start is None:
                self._ramp_start = t
            ramp = min(1.0, (t - self._ramp_start) / self.soft_start)
            blended = [cur + ramp * (tg - cur)
                       for cur, tg in zip(self._current_pos, raw)]
            commands = Float64MultiArray()
            commands.data = [clamp_joint(name, v) for name, v in zip(JOINT_ORDER, blended)]
            self.cmd_pub.publish(commands)
        self.foot_pub.publish(feet)

        gait_msg = String()
        gait_msg.data = f"{self.gait.name} balance={self._balance_name()} state={'ok' if self._joint_states_ok else 'init'}"
        self.gait_pub.publish(gait_msg)

    def _balance_name(self):
        if isinstance(self.balance, PIDBalanceController):
            return "pid"
        if isinstance(self.balance, DCMBalanceController):
            return "mpc"
        return "none"

    def _solve_all(self, targets):
        q = []
        for leg, target in zip(LEGS, targets):
            cmd = ik_foot(leg, target)
            q.extend(clamp_joint(name, value)
                     for name, value in zip(leg.joint_names, cmd.tolist()))
        return q

    def _foot_polygon_centroid(self, t, vx, vy, wz):
        cx, cy, n = 0.0, 0.0, 0
        for i, leg in enumerate(LEGS):
            foothold = np.array(self._footholds[leg.name])
            stroke = np.array(self.gait.stance_velocity(vx, vy, wz, leg))
            stroke_mag = np.linalg.norm(stroke) * self.gait.period * self.gait.duty
            if stroke_mag > self.max_stroke:
                stroke = stroke * (self.max_stroke / stroke_mag)
            xy, stance, u = self.gait.trajectory(t, foothold, stroke, i)
            if stance:
                cx += xy[0]
                cy += xy[1]
                n += 1
        return [cx / n if n else 0.0, cy / n if n else 0.0]


def main(args=None):
    rclpy.init(args=args)
    node = QuadrupedControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()