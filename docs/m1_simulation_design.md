# M1 — Simulation World & Robot Design Notes

## Why We Use Kinematic Velocity Control (Instead of 12-Joint Leg MPC)
The core goal of `strider_ws` is developing and stress-testing the **autonomy brain**:
- state estimation under slip (`ESKF`),
- probabilistic 2.5D elevation mapping,
- traversability scoring,
- terrain-aware planning & local obstacle avoidance,
- safety Lifecycle FSM and deterministic fault-injected acceptance testing.

So the quadruped URDF models the full 4-leg Spot/Go2-class footprint (`0.64 × 0.30 m`, `0.39 m` standing height) and realistic sensors, while driving the torso via Gazebo's `VelocityControl` system (`/cmd_vel`). This lets the robot move reliably over flat floors and ramps without spending months on low-level joint balance control.

## Warehouse Zones (`worlds/warehouse.sdf`, 24 m × 18 m)
| Zone | Coordinates | Purpose |
|---|---|---|
| Flat corridor (spawn) | `x ∈ [-10, -2]`, `y ∈ [-2, 2]` | Baseline motion & calibration |
| Debris & cables | `x ∈ [-4.5, -1.8]`, `y ∈ [-1.2, 1.2]` | Roughness & obstacle avoidance |
| Walkable ramp (~9.9°) | `x ∈ [0.0, 4.0]`, `y ∈ [1.5, 4.0]` | Low-cost elevation climb to `z = 0.70 m` |
| Steep stairs (~21.3°, 0.175 m risers) | `x ∈ [2.2, 4.0]`, `y ∈ [-4.0, -1.5]` | High-cost / blocked terrain test |
| Raised loading platform | `x ∈ [4.0, 8.0]`, `y ∈ [-4.0, 4.0]` | Elevated goal zone (`z = 0.70 m`) |
| Storage racks & pallets | North/South flanks | Narrow aisle clearance checks |
| Moving worker | `x = -0.9`, `y ∈ [-3.2, 3.2]` | Dynamic obstacle avoidance |

## Coordinate Frames
```text
world  (ground-truth eval only)
base_footprint  (ground projection, z = 0)
  └── base_link  (torso center, z = +0.39 m)
        ├── imu_link            (100 Hz IMU)
        ├── lidar_link          (10 Hz, 360×16 3D GPU LiDAR)
        └── camera_link         (15 Hz, 320×240 RGB-D)
              └── camera_optical_frame  (Z forward, X right, Y down)
```

## Bridged Topics (`config/bridge.yaml`)
| ROS 2 Topic | Type | Direction | Notes |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | Gz → ROS | Sim time |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | ROS → Gz | Velocity commands |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | Gz → ROS | Noisy IMU (100 Hz) |
| `/lidar/points` | `sensor_msgs/msg/PointCloud2` | Gz → ROS | 3D point cloud (10 Hz) |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Gz → ROS | RGB image (15 Hz) |
| `/camera/depth/image_raw` | `sensor_msgs/msg/Image` | Gz → ROS | Depth image (15 Hz) |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Gz → ROS | Intrinsics |
| `/ground_truth/odom` | `nav_msgs/msg/Odometry` | Gz → ROS | **Evaluation ONLY — never fed to estimator/planner** |
