# M3 — State Estimator (15-DOF ESKF + Mahalanobis Slip Gating)

## What It Solves
- **IMU (`/imu/data`)** is fast (100 Hz) and immune to foot slip, but its small biases drift over time.
- **Leg Odometry (`/leg_odom`)** keeps velocity bounded on solid ground, but **lies sharply when feet slip**.
- The ESKF fuses both without ever touching `/ground_truth/odom` (which is strictly evaluation-only).

## 15-DOF Error-State Formulation
| Component | Nominal State | Error State ($\delta x$) |
|---|---|---|
| Position (`odom`) | $p \in \mathbb{R}^3$ | $\delta p$ (indices 0..2) |
| Velocity (`odom`) | $v \in \mathbb{R}^3$ | $\delta v$ (indices 3..5) |
| Orientation (`body → odom`) | unit quaternion $q$ | small angle $\delta\theta$ (indices 6..8) |
| Accelerometer bias (`body`) | $b_a \in \mathbb{R}^3$ | $\delta b_a$ (indices 9..11) |
| Gyroscope bias (`body`) | $b_g \in \mathbb{R}^3$ | $\delta b_g$ (indices 12..14) |

## Mahalanobis Foot-Slip Gate
When a body-frame velocity measurement $z$ arrives from `/leg_odom`:
$$r = z - R^T v, \qquad S = H P H^T + R_{\text{meas}}, \qquad d = \sqrt{r^T S^{-1} r}$$
If $d > \text{threshold}$ (default `3.5`, ~99% gate for $\chi^2_3$), the update is **rejected**, `slip_detected` is set to `true`, and `degraded` is raised after `max_consecutive_rejections` or if covariance grows beyond safety limits.

## Topics
- Subscribes: `/imu/data` (`BEST_EFFORT`), `/leg_odom` (`RELIABLE`)
- Publishes: `/state_estimator/odom` (`RELIABLE`), `/estimator/health` (`RELIABLE`), TF `odom → base_footprint`

## Inspecting Drift in PlotJuggler
1. Launch `ros2 launch strider_state_estimator sim_with_estimator.launch.py`.
2. Open `ros2 run plotjuggler plotjuggler` → subscribe to `/state_estimator/odom`, `/leg_odom`, `/ground_truth/odom`, and `/estimator/health`.
3. Overlay `pose/pose/position/x` from all three topics while injecting `FAULT_FOOT_SLIP` (`fault_type: 1`) — watch `/leg_odom` jump while `/state_estimator/odom` stays glued to `/ground_truth/odom` and `/estimator/health/slip_detected` flips to `1`.
