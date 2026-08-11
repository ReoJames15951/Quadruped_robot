# Quadruped Locomotion Pipeline (ROS 2 + Gazebo)

A dynamic 12-DOF quadruped with progress in Gazebo, driven by **custom** IK gait
generation (trot / crawl) and a **closed-loop balance controller** using IMU
feedback. No pre-built quadruped drivers: the controller, gait planner, IK/FK
solver and balance loops are implemented from scratch in this workspace.

```
quadruped_ws/
└── src/
    ├── quadruped_description/    URDF/xacro model, ros2_control interfaces, RViz config
    ├── quadruped_controller/     Custom IK + gait + balance controller (Python)
    └── quadruped_bringup/        One-command launch: Gazebo + robot + controllers
```

## Architecture

```
 Gimbal                              ---------->  Gazebo  ----------+
 /cmd_vel (Twist)                        |        + ground          |
        |                                |        |                 |
        v                                |        v                 |
 [ quadruped_controller ]  pos commands  |  [ joint_group_position ]|
   |   |   |   |                         |  controller              |
   |   |   |   +------- Float64MultiArray|        ^                 |
   |   |   +-- IK/FK (per leg)     -------+        |                 |
   |   +-- Gait (trot/crawl)  <-  foot targets    |   IMU + joint    |
   +-- Balance (PID or DCM-MPC)  <-  roll/pitch   |   feedback       |
   +---------------- #  /imu/data + /joint_states -+                 |
```

- **Robot state**: `joint_group_position_controller` tracks commanded joint
  positions inside `gazebo_ros2_control`.
- **Locomotion node** publishes raw joint position targets every control tick
  (200 Hz) and consumes `/imu/data` + `/quadruped/joint_states` as feedback.
- **Balance** runs every tick and modifies the foot trajectories so the body
  attitude and CoM stay controlled.

## Robot model

Geometry (units: meters, kg):

| Part | Value |
|------|-------|
| Body | 0.32 x 0.16 x 0.07 box |
| Hips | x = ±0.13, y = ±0.06, body z |
| Thigh / shank | 0.16 / 0.16 |
| Hip gap / foothold lateral offset | 0.06 / 0.055 |
| Stand body height | 0.24 |

Joints (12 revolute): `front_left|front_right|rear_left|rear_right ×
(hip_abduction, hip_flexion, knee_flexion)`.

| Joint | Axis (in joint frame) | Actuator |
|-------|----------------------|----------|
| hip_abduction | ±x (outward mirror) | hip roll |
| hip_flexion | ±y (mirror) | sagittal hip |
| knee_flexion | ±y (mirror) | sagittal knee |

Right-side legs mirror the left side with negated joint axes, so legs on the
right read *negative* flexion values while tracing mirror-symmetric paths.

## Kinematics

`quadruped_controller/kinematics/leg.py` implements analytic IK/FK for the
3-DOF leg. In each leg-local frame the abduction pivot rotates the sagittal
plane outward, then a planar 2-link (hip flex + knee) solves:

```
r_plane = sqrt(y^2 + z^2)
D       = sqrt(x^2 + r_plane^2)
knee    = acos((D^2 - L1^2 - L2^2) / (2*L1*L2))
hip     = atan2(r_plane, x) - acos((L1^2 + D^2 - L2^2) / (2*L1*D))
abduction = atan2(y, -z)
```

FK is the exact inverse loop, so the controller can be validated offline with
round-trip tests (`test_ik_fk.py`, error < 1e-12). Out-of-workspace targets
are radially clamped to the reachable sphere.

## Gaits

`gaits/gait_base.py` drives each foot with a phase offset on a stride cycle.

| Gait | Duty | Foot phase offsets (FL, FR, RL, RR) |
|------|------|-------------------------------------|
| trot | 0.5  | (0.0, 0.5, 0.5, 0.0) – diagonal pairs |
| crawl| 0.75 | (0.0, 0.25, 0.5, 0.75) – wave gait, ≥3 feet down |

Foot trajectories are generated from commanded body velocity `(vx, vy, wz)`:
- **stance** foot sweeps backward with `stance_vel = -v - ω×r_leg`
- **swing** foot returns forward on a sinusoidal arc at `step_height`
- stroke is clamped to `max_stroke` to protect joint limits

## Balance control (`balance/`)

Two interchangeable loops (select via `balance:=`):

1. **PID (`pid`)** — attitude feedback on body roll/pitch from the IMU:
   ```
   dx = -kp_pitch*pitch - kd_pitch*pitch_rate
   dy = -kp_roll *roll   - kd_roll *roll_rate
   ```
   applied to the command footholds (shifts the support polygon opposite to
   the tilt).

2. **DCM MPC (`mpc`)** — Divergent Component of Motion / Linear Inverted
   Pendulum receding-horizon controller. The 1-D dynamics `ζ̇ = ω(ζ - u)`
   (ζ = x + ẋ/ω) are discretized over an N-step horizon and solved as a
   small least-squares problem each tick (pure NumPy, no QP solver):

   ```
   minimize  Σ w_k (ζ_k - ζ_ref)² + r·Σ u_k²
   u* = (MᵀWM + rI)⁻¹ MᵀW (ζ_ref − A^k·ζ)
   ```

   `ω = sqrt(g/h)` from the stand height. The CoM state is reconstructed from
   the stance footprint centroid and the IMU attitude:
   `x ≈ centroid_x − h·tan(pitch)`. The MPC output is the commanded CoP shift,
   realized by translating the commanded footholds. Tuned at equilibrium it
   returns zero control; a disturbed DCM is brought back over the horizon
   (see `test_mpc_closed_loop_converges`).

## Build & run (Ubuntu 22.04, ROS 2 Humble + Gazebo Classic)

```bash
sudo apt install ros-humble-desktop \
  ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-xacro ros-humble-controller-manager ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui ros-humble-rviz2

source /opt/ros/humble/setup.bash
cd ~/quadruped_ws
colcon build --symlink-install
source install/setup.bash

ros2 launch quadruped_bringup quadruped.launch.py
```

Then drive with teleop (use the standalone `teleop_twist_keyboard` if
installed, or `ros2 topic pub`) — remember a steady command to start walking:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
# or
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.15}}' --rate 10
```

Useful topics:

| Topic | Type | Description |
|-------|------|-------------|
| `/quadruped/joint_group_position_controller/commands` | Float64MultiArray | 12 joint targets (read-only feedback) |
| `/quadruped/foot_pose` | PoseArray | commanded feet in `base_link` (RViz) |
| `/quadruped/gait_state` | String | active gait + balance mode |
| `/cmd_vel` | Twist | velocity command (x, y, yaw) |
| `/imu/data` | Imu | IMU used for balance |
| `/quadruped/joint_states` | JointState | current joint feedback |

Bundle with alternative controller:

```bash
ros2 launch quadruped_bringup quadruped.launch.py balance:=mpc
ros2 launch quadruped_bringup quadruped.launch.py gait:=crawl
```

Challenge the balance loop on uneven terrain (built-in bumpy world):

```bash
ros2 launch quadruped_bringup quadruped.launch.py world:=bumpy
```

Standalone pieces:

```bash
ros2 launch quadruped_description display.launch.py      # model + RViz (no sim)
ros2 launch quadruped_controller quadruped_controller.launch.py
```

Run the offline validation suite (no ROS needed):

```bash
cd src/quadruped_controller
python3 -m pytest test -q     # IK/FK round-trip, gait continuity, MPC, config cross-checks
```

The suite also cross-checks configuration consistency: the YAML controller
joint list, the xacro leg-macro invocations and the Python `JOINT_ORDER` must
all agree, the raw commanded angles must stay inside the URDF limits, and the
spawn stand pose must be reachable — catching configuration drift before you
ever launch Gazebo.

## Tuning knobs

- Gait: `stride_frequency`, `step_height`, `max_stroke`, `body_height`.
- PID balance: `balance_kp_roll/kd/pitch` — raise P until the tilt overshoots,
  then raise D.
- MPC: `mpc_omega` (≈ sqrt(9.81/0.24) ≈ 6.4 at stand height; lower for a
  softer response), `mpc_horizon`.
- Startup: `soft_start_duration` (default 1 s) — the node holds commands at the
  spawned joint state and ramps to the stand pose, so it never fights the
  position controller at spawn.

## Notes & extension ideas

- The MPC here regulates the DCM/CoP at the kinematic level. A full
  force-distribution QP (GRF-based MPC over the stance legs) is the natural
  next step: receive the DCM error from this node and distribute GRFs through
  the stance polygon.
- Body height control is open-loop (flat ground assumed). Adding vertical CoM
  estimation from joint states and a height-correcting term closes that loop.
- A bump / slope world makes the IMU balance loop visibly engage.