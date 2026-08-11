# Architecture

```
                      ┌──────────────────────────────────────────────────────────────┐
                      │                        Gazebo (ODE)                          │
                      │  12-DOF rigid body   IMU  /imu/data    /quadruped/joint_states│
                      └───────▲───────────────▲──────────────────▲───────────────────┘
                              │ commanded     │ attitude/accel   │ joint pos/vel
          /cmd_vel ──────────┐ │ positions     │                  │
        ┌────────────────────┼─┼───────────────┴──────────────────┴──────┐
        │                    │ │                                         │
        │            ┌───────▼─▼─────────────────────────────────────────▼───┐
        │            │                 quadruped_controller                 │
        │            │                                                      │
        │            │  Safety     ── watchdog · estop service · saturation │
        │            │  State est. ── EKF(IMU) + leg odometry (stance J·q̇)  │
        │            │  Terrain    ── slope estimate → balance feedforward  │
        │            │  Contact    ── estimator + swing gating              │
        │            │  Gait       ── trot / crawl phase scheduler          │
        │            │  Balance    ── PID  |  DCM-MPC → CoP reference       │
        │            │  GRF MPC    ── constrained force distribution        │
        │            │  IK/FK      ── analytic leg solver + limits          │
        │            └───────────────┬──────────────────────────────────────┘
        │               position cmd │ Float64MultiArray
        └───────────────────────▶    ▼
                  ros2_control (joint_group_position_controller)
```

## Control loop (200 Hz)

```
t = sim clock
velocity = saturate(watchdog(cmd_vel))            # safety holds if stale / estop
EKF predict(IMU accel + attitude)                 # propagate CoM state
EKF update(leg-odometry velocity from stance feet)
polygon = stance foot centroid
roll_err, pitch_err = IMU attitude (- slope feedforward)
balance → CoP / foot-shift command (dx, dy)
   balance == "mpc": DCM-MPC over LIPM horizon
   balance == "pid": attitude PID
   optional: GRF distributor checks friction/force feasibility, trims dx, dy
foot targets = gait trajectory + balance shift (+ contact gated swing stalling)
12 joint commands = IK(foot targets), clamped, blend-shifted from spawn pose
```

## Module map

| Module | Responsibility | Offline-tested |
|--------|----------------|----------------|
| `balance/pid_balance.py` | attitude PID foot shift | yes |
| `balance/mpc_balance.py` | DCM/LIPM least-squares MPC | yes |
| `balance/grf_mpc.py` | GRF distribution with friction cones (PGS projection) | yes |
| `contact/contact_estimator.py` | force+height contact, swing gate | yes |
| `state_estimation/ekf.py` | 9-DoF EKF (IMU + velocity) | yes |
| `state_estimation/leg_odometry.py` | numeric Jacobian → body velocity | yes |
| `terrain/slope_estimator.py` | ground-plane fit → pitch/roll ref | yes |
| `safety/watchdog.py` | velocity saturation, timeout, estop | yes |
| `gaits/gait_base.py` | trot/crawl foot phasing | yes |
| `kinematics/leg.py` | analytic IK/FK (+ mirror frames) | yes |
| `kinematics/robot_model.py` | single source of geometric constants | yes |

See `README.md` for the data-flow topics and `tuning.md` for gains.