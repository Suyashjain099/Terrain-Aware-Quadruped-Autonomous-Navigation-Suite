# M2 — Fault Injection & Baseline Motion

## Why Fault Injection Exists
Testing autonomy bugs on a real quadruped is dangerous, and clean simulations hide edge cases. `strider_fault_injector` sits cleanly between Gazebo's raw sensor topics and the autonomy stack so every downstream package (**M3–M6**) is stress-tested against **repeatable** faults using fixed random seeds (`std::mt19937_64`).

```text
/imu/data_raw           ──►                     ──► /imu/data             (drifted gyro)
/lidar/points           ──► strider_fault_      ──► /lidar/points_faulted (blackout / drops)
/camera/depth/image_raw ──►   injector_node     ──► /camera/depth/image_faulted
/ground_truth/odom      ──► (eval truth -> leg) ──► /leg_odom             (noisy + foot slip)
```

> **Strict Separation Rule:** `/ground_truth/odom` is only used inside `strider_fault_injector` (to synthesize realistic noisy `/leg_odom`) and the M6 evaluator. The **ESKF** and **planner** never read `/ground_truth/odom` directly.

## Architecture
- **Pure C++20 Library:** `include/strider_fault_injector/fault_engine.hpp` + `src/fault_engine.cpp` (zero ROS headers, zero hot-loop heap allocation, tested directly with `GTest`).
- **Thin ROS 2 Wrapper:** `src/fault_injector_node.cpp` (QoS discipline: `BEST_EFFORT` for high-rate sensors, `RELIABLE` for `/leg_odom`, `/fault_injector/events`, and services).

## Triggering Faults Manually
| `fault_type` | Fault | `magnitude` Meaning |
|---|---|---|
| `1` | `FAULT_FOOT_SLIP` | Slip velocity intensity (m/s) |
| `2` | `FAULT_IMU_GYRO_DRIFT` | Gyro bias ramp rate (rad/s²) |
| `3` | `FAULT_LIDAR_DROPOUT` | Drop probability `0..1` (`1.0` = total blackout) |
| `4` | `FAULT_DEPTH_DROPOUT` | Drop probability `0..1` (`1.0` = total blackout) |
| `5` | `FAULT_DYNAMIC_OBSTACLE` | Scenario dynamic-obstacle trigger event |

```bash
# Inject deterministic foot slip for 5 seconds
ros2 service call /fault_injector/inject strider_msgs/srv/InjectFault \
  "{fault_type: 1, enable: true, magnitude: 0.8, duration_sec: 5.0, seed: 42}"

# Clear all active faults
ros2 service call /fault_injector/clear strider_msgs/srv/ClearFaults "{}"
```
