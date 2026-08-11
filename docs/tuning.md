# Tuning guide

## Start simple

Launch the default PID stand first, then raise gains only once the robot
tracks a pose.

```bash
ros2 launch quadruped_bringup quadruped.launch.py    # trot + pid
# stand: it should be stable before you drive
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.12}}' --rate 10
```

## Balance (PID)

All reachable at runtime:

| Parameter | Meaning | Typical |
|-----------|---------|---------|
| `balance_kp_roll`, `balance_kp_pitch` | stiffness against tilt | 0.2 – 0.5 |
| `balance_kd_roll`, `balance_kd_pitch` | damping on tilt rate | 0.03 – 0.10 |

Procedure: raise `kp` until the body oscillates, then add `kd` until the
oscillation stops. Each axis independently. Watch the trend in `/quadruped/gait_state`.

## Balance (MPC / DCM)

| Parameter | Meaning | Typical |
|-----------|---------|---------|
| `mpc_omega` | pendulum frequency √(g/h) | 6.4 at 0.24 m stand height |
| `mpc_horizon` | receding horizon steps | 8 – 12 |
| `mpc_omega` lower → softer, more conservative CoP |

```bash
ros2 launch quadruped_bringup quadruped.launch.py balance:=mpc
```

## Force distribution (GRF)

```bash
ros2 launch quadruped_bringup quadruped.launch.py balance:=mpc grf_distribution:=true
```

`/quadruped/grf` carries 4×3 per-foot forces. If the requested CoP leaves the
support polygon the distributor reduces the command until the friction
constraints hold.

## Terrain

```bash
ros2 launch quadruped_bringup quadruped.launch.py world:=bumpy balance:=pid slope_compensation:=true
```

Slope feedforward subtracts the fitted ground tilt from the attitude error so
the balance loop only rejects the residual.

## Contact-aware swing

```bash
ros2 launch quadruped_bringup quadruped.launch.py contact_gated:=true
```

Feet are held in stance until contact is confirmed (0.5 s timeout forces the
swing). Best combined with `slope_compensation` on uneven ground.

## Safety knobs

| Parameter | Meaning |
|-----------|---------|
| `velocity_max_linear`, `velocity_max_angular` | command limits |
| `command_timeout` | stop if /cmd_vel goes stale (s) |
| `soft_start_duration` | ramp-in from spawn pose (s) |

Estop (any time during a run):

```bash
ros2 service call /quadruped/estop std_srvs/srv/SetBool '{data: false}'   # stop
ros2 service call /quadruped/estop std_srvs/srv/SetBool '{data: true}'    # resume
```