import math

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from geometry_msgs.msg import Twist, PoseArray, Pose, Point
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import SetBool

from quadruped_controller.kinematics import (
    LEGS,
    JOINT_ORDER,
    SIDE,
    FOOTHOLD_LATERAL,
    STAND_BODY_HEIGHT,
    BODY_MASS,
    GRAVITY,
    ik_foot,
    fk_foot,
    clamp_joint,
)
from quadruped_controller.gaits import trot_gait, crawl_gait
from quadruped_controller.balance import PIDBalanceController, DCMBalanceController, GRFDistributor
from quadruped_controller.safety import VelocitySaturator, CommandWatchdog, Estop
from quadruped_controller.contact import ContactEstimator, SwingGate
from quadruped_controller.terrain import SlopeEstimator
from quadruped_controller.state_estimation import PoseEstimatorEKF, body_velocity_from_legs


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


class QuadrupedControllerNode(Node):
    def __init__(self):
        super().__init__("quadruped_controller")

        self.declare_parameter("control_rate", 200.0)
        self.declare_parameter("stride_frequency", 1.8)
        self.declare_parameter("gait", "trot")
        self.declare_parameter("body_height", STAND_BODY_HEIGHT)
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
        self.declare_parameter("velocity_max_linear", 0.4)
        self.declare_parameter("velocity_max_angular", 1.0)
        self.declare_parameter("command_timeout", 0.5)
        self.declare_parameter("contact_gated", False)
        self.declare_parameter("slope_compensation", False)
        self.declare_parameter("grf_distribution", False)
        self.declare_parameter("estimate_state", True)

        self.control_rate = self.get_parameter("control_rate").value
        self.stride_frequency = self.get_parameter("stride_frequency").value
        self.body_height = self.get_parameter("body_height").value
        self.step_height = self.get_parameter("step_height").value
        self.max_stroke = self.get_parameter("max_stroke").value
        self.soft_start = self.get_parameter("soft_start_duration").value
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

        self.saturator = VelocitySaturator(
            max_linear=self.get_parameter("velocity_max_linear").value,
            max_angular=self.get_parameter("velocity_max_angular").value,
        )
        self.watchdog = CommandWatchdog(
            timeout=self.get_parameter("command_timeout").value)
        self.estop = Estop(started=True)
        self.contact = ContactEstimator()
        self.gate = SwingGate(timeout=max(0.5, 1.2 * period))
        self.slope = SlopeEstimator()
        self.grf = GRFDistributor(mass=BODY_MASS, g=GRAVITY)
        self.ekf = PoseEstimatorEKF(dt=1.0 / self.control_rate)

        self._contact_gated = self.get_parameter("contact_gated").value
        self._slope_comp = self.get_parameter("slope_compensation").value
        self._grf = self.get_parameter("grf_distribution").value
        self._estimate = self.get_parameter("estimate_state").value

        self._lin_vel = [0.0, 0.0]
        self._ang_vel = 0.0
        self._imu = {"roll": 0.0, "pitch": 0.0, "roll_rate": 0.0, "pitch_rate": 0.0,
                     "x": 0.0, "y": 0.0, "x_dot": 0.0, "y_dot": 0.0,
                     "vx_cmd": 0.0, "vy_cmd": 0.0}
        self._accel_body = np.zeros(3)
        self._last_polygon = [0.0, 0.0]
        self._joint_states_ok = False
        self._current_pos = None
        self._current_vel = {}
        self._joint_pos = {}
        self._ramp_start = None
        self._last_commands = None

        self._footholds = {}
        for leg in LEGS:
            fwd, lat = SIDE[leg.name]
            self._footholds[leg.name] = [fwd, leg.ly + lat * FOOTHOLD_LATERAL,
                                         -self.body_height]

        self.cmd_pub = self.create_publisher(
            Float64MultiArray, "/quadruped/joint_group_position_controller/commands", 10)
        self.foot_pub = self.create_publisher(PoseArray, "/quadruped/foot_pose", 10)
        self.gait_pub = self.create_publisher(String, "/quadruped/gait_state", 10)
        self.grf_pub = self.create_publisher(Float64MultiArray, "/quadruped/grf", 10)
        self.state_pub = self.create_publisher(Float64MultiArray, "/quadruped/state", 10)

        self.create_subscription(Twist, "/cmd_vel", self._cmd_cb, 5)
        self.create_subscription(Imu, "/imu/data", self._imu_cb, 5)
        self.create_subscription(JointState, "/quadruped/joint_states", self._js_cb, 5)
        self.create_service(SetBool, "/quadruped/estop", self._estop_cb)

        self.timer = self.create_timer(1.0 / self.control_rate, self._step)

    def _cmd_cb(self, msg):
        vx, vy, wz = self.saturator.apply(msg.linear.x, msg.linear.y, msg.angular.z)
        self._lin_vel = [vx, vy]
        self._ang_vel = wz
        self.watchdog.notify(self._now())

    def _imu_cb(self, msg):
        roll, pitch, yaw = quat_to_rpy(
            [msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w])
        self._imu["roll"] = roll
        self._imu["pitch"] = pitch
        self._imu["roll_rate"] = msg.angular_velocity.x
        self._imu["pitch_rate"] = msg.angular_velocity.y
        self._imu["vx_cmd"] = self._lin_vel[0]
        self._imu["vy_cmd"] = self._lin_vel[1]
        self._accel_body = np.array([
            msg.linear_acceleration.x, msg.linear_acceleration.y,
            msg.linear_acceleration.z])

    def _js_cb(self, msg):
        pos = dict(zip(msg.name, msg.position))
        vel = dict(zip(msg.name, msg.velocity))
        if all(name in pos for name in JOINT_ORDER):
            self._current_pos = [pos[name] for name in JOINT_ORDER]
            self._joint_pos = pos
            self._current_vel = vel
            self._joint_states_ok = True

    def _estop_cb(self, request, response):
        if request.data:
            self.estop.request_start()
            response.message = "start"
        else:
            self.estop.request_stop()
            response.message = "stop"
        response.success = True
        return response

    def _step(self):
        t = self._now()
        vx, vy = self._lin_vel
        wz = self._ang_vel
        if self.watchdog.expired(t) or not self.estop.is_running():
            vx, vy, wz = 0.0, 0.0, 0.0

        if self._estimate:
            self._update_state_estimate()

        polygon = self._foot_polygon_centroid(t, vx, vy, wz)

        roll_err = self._imu["roll"]
        pitch_err = self._imu["pitch"]
        if self._slope_comp:
            pitch_ref, roll_ref, _ = self._estimate_slope()
            pitch_err -= pitch_ref
            roll_err -= roll_ref

        balance_dx, balance_dy = 0.0, 0.0
        if self.balance is not None:
            self._imu["x_dot"] = (polygon[0] - self._last_polygon[0]) * self.control_rate
            self._imu["y_dot"] = (polygon[1] - self._last_polygon[1]) * self.control_rate
            self._last_polygon = list(polygon)
            if self._estimate:
                self._imu["x"] = float(self.ekf.x[0])
                self._imu["y"] = float(self.ekf.x[1])
                self._imu["x_dot"] = float(self.ekf.x[3])
                self._imu["y_dot"] = float(self.ekf.x[4])
            else:
                self._imu["x"] = polygon[0] - self.body_height * math.tan(self._imu["pitch"])
                self._imu["y"] = polygon[1] - self.body_height * math.tan(self._imu["roll"])
            ctrl_dict = dict(self._imu)
            ctrl_dict["roll"] = roll_err
            ctrl_dict["pitch"] = pitch_err
            balance_dx, balance_dy = self.balance.update(ctrl_dict)

        stance_xy = self._compute_stance_feet(t, vx, vy, wz)

        targets = []
        feet = PoseArray()
        feet.header.frame_id = "base_link"
        feet.header.stamp = self.get_clock().now().to_msg()

        for i, leg in enumerate(LEGS):
            foothold = np.array(self._footholds[leg.name])
            stroke = np.array(self.gait.stance_velocity(vx, vy, wz, leg))
            stroke_mag = np.linalg.norm(stroke) * self.gait.period * self.gait.duty
            if stroke_mag > self.max_stroke:
                stroke = stroke * (self.max_stroke / stroke_mag)
            xy, stance, u = self.gait.trajectory(t, foothold, stroke, i)
            if self._contact_gated and not stance:
                contact = self.contact_ok(i)
                allowed, _ = self.gate.update(i, t, True, contact)
                if not allowed:
                    stance = True
                    u = 0.0
            target = [float(xy[0]) + balance_dx, float(xy[1]) + balance_dy]
            if stance:
                target.append(-self.body_height)
            else:
                target.append(-self.body_height + self.gait.swing_height(self.step_height, u))
            targets.append(target)

            pose = Pose()
            pose.position = Point(x=target[0], y=target[1], z=target[2])
            feet.poses.append(pose)

        if self._grf:
            balance_dx, balance_dy = self._constrain_with_grf(stance_xy, balance_dx, balance_dy)
            for target in targets:
                target[0] += balance_dx
                target[1] += balance_dy

        raw = self._solve_all(targets)
        if self._current_pos is not None:
            if self._ramp_start is None:
                self._ramp_start = t
            ramp = min(1.0, (t - self._ramp_start) / self.soft_start)
            blended = [cur + ramp * (tg - cur)
                       for cur, tg in zip(self._current_pos, raw)]
            commands = Float64MultiArray()
            commands.data = [float(clamp_joint(name, v))
                             for name, v in zip(JOINT_ORDER, blended)]
            self.cmd_pub.publish(commands)
            self._last_commands = commands.data

        self.foot_pub.publish(feet)
        self._publish_diagnostics(t)

    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _update_state_estimate(self):
        rpy = [self._imu["roll"], self._imu["pitch"], 0.0]
        self.ekf.predict(self._accel_body, rpy, 1.0 / self.control_rate)
        if self._joint_states_ok:
            mask = self._foot_stance_mask_from_joints()
            v_odo, _ = body_velocity_from_legs(
                self._joint_pos, self._current_vel, mask)
            self.ekf.update_velocity(v_odo)

    def _foot_stance_mask_from_joints(self):
        mask = []
        for leg in LEGS:
            q = [self._joint_pos[name] for name in leg.joint_names]
            p = fk_foot(leg, q)
            height = p[2] + self.body_height
            mask.append(bool(abs(height) < 0.02))
        return mask

    def contact_ok(self, leg_index):
        if self._joint_states_ok:
            leg = LEGS[leg_index]
            q = [self._joint_pos[name] for name in leg.joint_names]
            p = fk_foot(leg, q)
            height = p[2] + self.body_height
            return bool(abs(height) < 0.02)
        return True

    def _estimate_slope(self):
        if not self._joint_states_ok:
            return 0.0, 0.0, 0.0
        feet = []
        for leg in LEGS:
            q = [self._joint_pos[name] for name in leg.joint_names]
            p = fk_foot(leg, q)
            feet.append([float(p[0]), float(p[1]), float(p[2]) + self.body_height])
        return self.slope.estimate(feet)

    def _compute_stance_feet(self, t, vx, vy, wz):
        stance_xy = []
        for i, leg in enumerate(LEGS):
            foothold = np.array(self._footholds[leg.name])
            stroke = np.array(self.gait.stance_velocity(vx, vy, wz, leg))
            stroke_mag = np.linalg.norm(stroke) * self.gait.period * self.gait.duty
            if stroke_mag > self.max_stroke:
                stroke = stroke * (self.max_stroke / stroke_mag)
            xy, stance, u = self.gait.trajectory(t, foothold, stroke, i)
            if stance:
                stance_xy.append([float(xy[0]), float(xy[1])])
        return np.array(stance_xy) if stance_xy else np.zeros((0, 2))

    def _constrain_with_grf(self, stance_xy, dx, dy):
        if stance_xy.shape[0] == 0:
            return dx, dy
        centroid = stance_xy.mean(axis=0)
        cop = centroid + np.array([dx, dy])
        accel = np.array([self._imu["x_dot"], self._imu["y_dot"]])
        result = self.grf.solve(stance_xy, cop=cop, accel=accel)
        if not result.feasible:
            scale = 0.5
            for _ in range(5):
                cop_scaled = centroid + np.array([dx, dy]) * scale
                result = self.grf.solve(stance_xy, cop=cop_scaled, accel=accel)
                if result.feasible:
                    dx, dy = dx * scale, dy * scale
                    break
                scale *= 0.5
        forces = result.forces.flatten().tolist()
        self._publish_grf(forces)
        return dx, dy

    def _publish_grf(self, forces):
        msg = Float64MultiArray()
        msg.data = [float(v) for v in forces]
        self.grf_pub.publish(msg)

    def _solve_all(self, targets):
        q = []
        for leg, target in zip(LEGS, targets):
            cmd = ik_foot(leg, target)
            q.extend(float(clamp_joint(name, value))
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

    def _publish_diagnostics(self):
        gait_msg = String()
        flags = "ok" if self._joint_states_ok else "init"
        if not self.estop.is_running():
            flags += " estop"
        gait_msg.data = (f"{self.gait.name} balance={self._balance_name()} "
                         f"state={flags} contacts={self._contacts_summary()}")
        self.gait_pub.publish(gait_msg)
        if self._estimate:
            state_msg = Float64MultiArray()
            state_msg.data = [float(v) for v in self.ekf.x[:6]]
            self.state_pub.publish(state_msg)

    def _contacts_summary(self):
        if not self._joint_states_ok:
            return "n/a"
        return "".join("1" if self.contact_ok(i) else "0" for i in range(len(LEGS)))

    def _balance_name(self):
        if isinstance(self.balance, PIDBalanceController):
            return "pid"
        if isinstance(self.balance, DCMBalanceController):
            return "mpc"
        return "none"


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