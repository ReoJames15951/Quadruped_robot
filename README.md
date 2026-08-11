# Quadruped Locomotion Pipeline (ROS 2 + Gazebo)

A dynamic 12-DOF quadruped with arbitrary progress in Gazebo, driven by **custom** IK gait
generation (trot / crawl) and a **closed-loop balance stack** using IMU feedback. No pre-built
quadruped drivers: the controller, gait planner, IK/FK solver, state estimator,
force-distribution MPC and safety layers are implemented from scratch in this workspace.

[![CI](https://github.com/ReoJames15951/Quadruped_robot/actions/workflows/ci.yml/badge.svg)](https://github.com/ReoJames15951/Quadruped_robot/actions/workflows/ci.yml)

## Highlights

- **Two-step force balance**: an outer DCM/LIPM MPC (receding-horizon least squares, pure NumPy)
  computes the desired CoP; an inner GRF distributor (projection solver with friction cones)
  allocates per-foot forces and rejects infeasible CoP commands.
- **State estimation**: 9-DoF EKF fusing IMU accelerometer/attitude with leg-odometry body
  velocity (foot Jacobians), so balance is closed on an *estimate*, not a commanded polygon.
- **Contact-aware gaiting**: force/height contact estimates gate swing so feet only lift from
  confirmed ground contact.
- **Terrain aware**: a ground-plane fit over stance feet feeds slope tilt into the balance
  reference instead of fighting it reactively.
- **Safety layer**: command saturation, `/cmd_vel` watchdog, joint-limit clamping, soft-start
  ramp, and an estop service.
- **Configuration cross-checks** in the offline suite keep the YAML, xacro and Python joint
  ordering from drifting apart.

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

   `ω = sqrt(g/h)` from the stand height. The CoM state is either taken from
   the EKF (`estimate_state:=true`, default) or reconstructed from the stance
   footprint centroid and the IMU attitude. The MPC output is the commanded
   CoP shift, realized by translating the commanded footholds. Tuned at
   equilibrium it returns zero control; a disturbed DCM is brought back over
   the horizon (see `test_mpc_closed_loop_converges`).

3. **GRF distribution (`grf_distribution:=true`)** — the CoP command from the
   DCM loop is turned into per-foot ground reactions by a constrained
   least-squares solver (projection onto support-polygon equalities and
   friction cones, PGS-style). Infeasible CoP commands are scaled back until
   the forces satisfy the constraints; results stream on `/quadruped/grf`.

## Build & run (Ubuntu 22.04, ROS 2 Humble + Gazebo Classic)

```bash
sudo apt install ros-humble-desktop \
  ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-xacro ros-humble-controller-manager ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui ros-humble-rviz2

source /opt/ros/humble/setup.bash
cd ~/quadruped_robot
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
| `/quadruped/gait_state` | String | active gait + balance mode + estop/contact flags |
| `/quadruped/grf` | Float64MultiArray | 4×3 per-foot ground reactions (GRF mode) |
| `/quadruped/state` | Float64MultiArray | EKF estimate [x y z vx vy vz] |
| `/cmd_vel` | Twist | velocity command (x, y, yaw) |
| `/imu/data` | Imu | IMU used for balance |
| `/quadruped/joint_states` | JointState | current joint feedback |
| `/quadruped/estop` | SetBool service | pause/resume locomotion |

Bundle with alternative controllers:

```bash
ros2 launch quadruped_bringup quadruped.launch.py balance:=mpc
ros2 launch quadruped_bringup quadruped.launch.py gait:=crawl
ros2 launch quadruped_bringup quadruped.launch.py balance:=mpc grf_distribution:=true   # force-level MPC
ros2 launch quadruped_bringup quadruped.launch.py contact_gated:=true slope_compensation:=true
```

Challenge the balance loop on uneven terrain (built-in bumpy world, see `docs/tuning.md`):

```bash
ros2 launch quadruped_bringup quadruped.launch.py world:=bumpy slope_compensation:=true
```

Standalone pieces:

```bash
ros2 launch quadruped_description display.launch.py      # model + RViz (no sim)
ros2 launch quadruped_controller quadruped_controller.launch.py
```

Run the offline validation suite and CI locally (no ROS needed, 48 tests):

```bash
cd src/quadruped_controller
python3 -m pytest test -q     # IK/FK, gaits, MPC, GRF, EKF, contact/terrain, safety, config
```

The suite cross-checks configuration consistency: the YAML controller joint
list, the xacro leg-macro invocations and the Python `JOINT_ORDER` must all
agree, the raw commanded angles must stay inside the URDF limits, and the
spawn stand pose must be reachable — catching configuration drift before you
ever launch Gazebo. The same suite runs on GitHub Actions and a full
`colcon build` + `colcon test` in a `ros:humble` container.

## Tuning knobs

- Gait: `stride_frequency`, `step_height`, `max_stroke`, `body_height`.
- PID balance: `balance_kp_roll/kd/pitch` — raise P until the tilt overshoots,
  then raise D.
- MPC: `mpc_omega` (≈ sqrt(9.81/0.24) ≈ 6.4 at stand height; lower for a
  softer response), `mpc_horizon`.
- Safety: `velocity_max_linear`, `velocity_max_angular`, `command_timeout`,
  `soft_start_duration`.
- Full parameter walkthrough + estop bring-up: `docs/tuning.md`.

## Notes & extension ideas

- The inner GRF distributor currently works on the CoP reference from the DCM
  controller. Extending it to a full GRF-based MPC (footfall planning over the
  horizon with force limits) is the next step — the DCM error and the stance
  polygon are already exposed.
- Body height control is open-loop on flat ground; the EKF already estimates
  vertical CoM, so a height-correcting term is a small add-on.
- A bump / slope world makes the IMU balance loop visibly engage.