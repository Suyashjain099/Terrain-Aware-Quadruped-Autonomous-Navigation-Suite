# Terrain-Aware Quadruped Autonomous Navigation Suite (`strider_ws`)

A **C++20 / ROS 2 Jazzy / Gazebo Harmonic** autonomy stack for a quadruped robot navigating uneven, cluttered industrial warehouses — built **without off-the-shelf `Nav2`** for core state estimation, mapping, traversability, planning, or mission control.

> **Core design principle:** every autonomy package separates a **pure C++20 algorithm library** (zero ROS dependencies, `Eigen3`-based, unit-tested with `GTest`) from a **thin ROS 2 wrapper node** (`tf2`, parameters, QoS discipline, and `rclcpp_lifecycle`). Ground truth (`/ground_truth/odom`) is strictly isolated for post-run evaluation and never fed to the estimator, mapper, or planner.

---

## Problem Statement

Standard wheeled warehouse AMRs rely on flat 2D LiDAR costmaps and `Nav2`. In real industrial facilities where legged robots operate, three things break standard 2D autonomy:

1. **Perception & Drop-Offs:** A 2D scan cannot distinguish a walkable loading ramp from steep stairs, low conduit pipes, debris, or a `0.70 m` platform cliff edge hidden in LiDAR shadow.
2. **State Estimation:** Walking over ramps, lips, and slippery floors injects harsh vibrations and foot-slip outliers that corrupt wheel/leg odometry and cause pose drift.
3. **Verification:** Debugging autonomy directly on legged hardware is unsafe and expensive, so algorithms must be stress-tested against deterministic sensor and slip faults in simulation first.

**What this suite solves:** given *any* reachable goal in `odom` coordinates, the robot fuses IMU + kinematic odometry while rejecting foot slip, builds a persistent probabilistic 2.5D elevation map live from 3D LiDAR, scores terrain geometry (slope, roughness, step height, vertical clearance, and shadow drop-off cliffs), plans risk-aware paths with a custom A\* + dynamic local rollout controller, and manages safety recoveries via a Lifecycle FSM — routing around debris, conduit pipes, stairs, moving workers, and platform edges while autonomously taking the ramp up **and back down** to reach destinations on any side.

---

## System Architecture

```mermaid
flowchart LR
    subgraph Sim["Gazebo Harmonic + Fault Layer"]
        GZ["Warehouse SDF\n& Quadruped URDF"] --> FI["strider_fault_injector\n(Slip, Drift, Dropouts)"]
    end

    subgraph Brain["Custom C++20 Autonomy Stack (No Nav2)"]
        FI -->|"/imu/data (BEST_EFFORT)\n/leg_odom"| ESKF["strider_state_estimator\n15-DOF ESKF + Mahalanobis Gate"]
        FI -->|"/lidar/points_faulted\n(BEST_EFFORT)"| EM["strider_elevation_map\n2.5D Ring-Buffer Kalman Grid"]
        ESKF -->|"/state_estimator/odom\n& tf2 (odom -> base_footprint)"| EM
        EM -->|"/elevation_map/grid"| TR["strider_traversability\nSVD Slope, Roughness,\nOutlier Filter & Cliff Guard"]
        TR -->|"/traversability/costmap\n(OccupancyGrid)"| PL["strider_planner\nRisk-Aware A* + DWB Rollout\n& Rear-Clearance Backup"]
        ESKF -->|"/estimator/health"| MS["strider_mission\nLifecycle 6-State FSM"]
        PL -->|"/planner/cmd_vel\n/planner/backup_cmd_vel\n/planner/path_blocked"| MS
        MS -->|"/cmd_vel (gated)\n/mission/enable\n/mission/backup_request"| GZ
        MS -.->|"/mission/enable\n(ZUPT gating)"| ESKF
    end
```

### Package Breakdown

| Package | Layer Split | Responsibility |
|---|---|---|
| [`strider_msgs`](src/strider_msgs) | ROS 2 IDL | Custom msgs/srvs: `MissionGoal`, `MissionStatus`, `EstimatorHealth`, `TraversabilityStats`, `FaultEvent`, `InjectFault`, `ClearFaults`. |
| [`strider_sim`](src/strider_sim) | Simulation | Industrial warehouse SDF (loading platform, `9.9°` green ramp, `0.175 m` blocked red stairs, racks, pallets, conduit pipe, moving worker), quadruped URDF/Xacro, `ros_gz_bridge`, and RViz2 layouts. |
| [`strider_fault_injector`](src/strider_fault_injector) | C++20 lib + ROS node | Deterministic (`<random>` seeded) injection of **foot slip**, **IMU gyro bias drift**, and **LiDAR/depth dropouts** via ROS 2 services. |
| [`strider_state_estimator`](src/strider_state_estimator) | C++20 lib + ROS node | 15-DOF **Error-State Kalman Filter (`ESKF`)** using continuous-time process noise discretization ($\sigma^2 \Delta t$), **Mahalanobis slip gating**, attitude fusion, and `ZUPT` when halted. |
| [`strider_elevation_map`](src/strider_elevation_map) | C++20 lib + ROS node | Persistent `32 × 24 m` (`0.20 m`) **2D ring-buffer 2.5D height grid** with recursive 1D Kalman fusion, range-dependent tilt variance propagation ($\sigma_z^2 = \sigma_{z0}^2 + r^2 \sigma_\theta^2$), obstacle decay, and 4-foot proprioceptive contact anchoring. |
| [`strider_traversability`](src/strider_traversability) | C++20 lib + ROS node | **Eigen SVD plane fitting** for local slope and roughness, step-height & vertical clearance checks, **3×3 median/outlier despeckle filter** (removes 1-cell ramp noise while preserving thin pipes, curbs, and stairs), and **ray-based drop-off shadow cliff detector**. |
| [`strider_planner`](src/strider_planner) | C++20 lib + ROS node | **Risk-aware 8-connected A\*** (exact Euclidean inflation + soft clearance ring, no diagonal corner-cutting, exact continuous goal coordinates, pinched-start escape) + **DWB-style local trajectory rollout** + rear-clearance-checked backup velocity generator. |
| [`strider_mission`](src/strider_mission) | C++20 lib + Lifecycle node | **`rclcpp_lifecycle` 6-state FSM** (`IDLE`, `NAVIGATING`, `WAITING_OBSTACLE`, `REPLANNING`, `DEGRADED_UNCERTAINTY`, `SAFE_STOP`) gating `/cmd_vel`, coordinating `ZUPT` and active backup recovery. |
| [`strider_tests`](src/strider_tests) | Python / Test | Automated headless acceptance scenario runner and Markdown benchmark report generator. |

### Key Technical Highlights
- **Zero-hardcoding autonomy:** neither the warehouse geometry nor `/ground_truth/odom` is ever exposed to the estimator, mapper, or planner. Moving or newly placed obstacles are detected live from `/lidar/points_faulted`.
- **Drop-off & cliff safety:** `min_rel_height_m: -1.2` captures the floor `0.70 m` below the loading platform; a ray-cast shadow detector seals rim cells across `UNKNOWN` wall shadows (`drop >= 0.25 m` and `drop/dist >= 0.36`), while `unknown_cost: 300` ensures A\* strongly prefers the observed green ramp over unmapped shortcuts.
- **No blind corner-cutting or quantization stalls:** A\* rejects diagonal moves past adjacent lethal cells and preserves exact continuous goal coordinates so `LocalController` and `MissionFsm` agree on `goal_tolerance_m`.
- **Deterministic fault & unit testing:** every pure C++20 library compiles and passes `GTest` independently without launching Gazebo.

---

## Verified Live Performance

Measured in headless Gazebo Harmonic with the full autonomy stack active (ground truth used strictly for scoring):

| Scenario | Description | Result | Time | Drift / Notes |
|---|---|---|---:|---|
| `ramp_base → ramp_climb → platform_center` | Cross cluttered floor, climb `9.9°` ramp onto `0.70 m` platform | **PASS** | `16.1 + 8.5 + 6.9 s` | `rep = 0`, `est.z` matches `gt.z` (`0.25 m` vs `0.25 m` mid-ramp) |
| `direct_home (0.0, 0.0)` | From **platform center**, navigate home with *no* ramp-exit waypoint | **PASS** | `44.0 s` | Autonomously routed north & down the green ramp; **`~0.12 m` total drift** (`rep = 0`) |
| `direct_east_dock (17.5, -2.0)` | From **platform center**, goal directly across the East `0.70 m` cliff | **PASS** | `80.3 s` | Checked East/South drop-offs, turned around, exited via green ramp, routed south around stairs; **`0.18 m X / 0.05 m Y / 0.00 m Z` drift over ~32 m (`~0.5%`)** |
| `stairs_base (9.5, -2.75)` | Approach blocked red stairs past `0.18 m` conduit pipe | **PASS** | `20.1 s` | Routed cleanly south around pipe (`rep = 0`, `blk = False`) |
| `east_dock (17.5, -2.0)` (from spawn) | Full-warehouse cross past moving worker & blocked stairs | **PASS** | `23.2 s` | Routed south around red stairs (`rep = 0`, `blk = False`) |

> Automated acceptance suite (**6/6 PASS — 100.0%**): see [docs/acceptance_report.md](docs/acceptance_report.md). Clean scenarios achieve **`ATE RMSE = 0.016–0.116 m`**, `slip_fault` holds **`ATE = 0.821 m`** (`69` slip rejections), and `p99` planning latency is **`1.48–5.56 ms`** *(target `< 50 ms`)*.

---

## Warehouse Coordinate Map

Spawn in Gazebo `(-8.0, 0.0)` corresponds to **`odom (0.0, 0.0)`** (`odom_x = gazebo_x + 8.0`, `odom_y = gazebo_y`):

![Warehouse odom coordinate map](docs/warehouse_odom_map.png)

| Landmark | `odom (x, y)` | Notes |
|---|---|---|
| Spawn / Home | `(0.0, 0.0)` | Flat concrete floor |
| Ramp Bottom | `(7.4, 2.75)` | Approach center of `9.9°` green ramp |
| Ramp Top | `(11.4, 2.75)` | Transitions onto `z = 0.70 m` platform |
| Platform Center | `(12.6, 0.0)` | Raised loading dock (`z = 0.70 m`, drop-offs N/E/S) |
| Red Stairs Base | `(9.5, -2.75)` | Steep `0.175 m` risers (intentionally blocked) |
| East Dock | `(17.5, -2.0)` | Far side behind loading platform |

---

## How to Use

### Prerequisites
- Keep your host minimal (on **Arch Linux**, do **not** install ROS 2 from the AUR).
- **Container image:** `docker/Dockerfile` provides **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic + `Ninja` + `ccache` + `CycloneDDS`**.
- Works with **Docker / `docker-compose`**, **VS Code Dev Containers** (`.devcontainer/`), or **Podman** (NVIDIA GPU example below).

### 1. Host Setup (Arch Linux + NVIDIA + Podman)
```bash
sudo pacman -S --needed nvidia-container-toolkit xorg-xhost
sudo nvidia-ctk cdi generate --output=/etc/cdi/nvidia.yaml
xhost +local:
```

### 2. Build & Enter Container
```bash
podman build -t strider_ws:jazzy-harmonic -f docker/Dockerfile .
podman run --rm --replace -it --name strider_dev --userns=keep-id \
  --device nvidia.com/gpu=all \
  -e DISPLAY=$DISPLAY -e QT_X11_NO_MITSHM=1 \
  -e XDG_RUNTIME_DIR=/tmp/runtime-strider \
  -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia \
  -e CYCLONEDDS_URI=file:///strider_ws/docker/cyclonedds_loopback.xml \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$PWD":/strider_ws:rw \
  localhost/strider_ws:jazzy-harmonic
```
> `CYCLONEDDS_URI` keeps DDS discovery on loopback so ROS 2 traffic does not flood local Wi-Fi/hotspots.

### 3. Build, Test, and Launch (Inside Container)
```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -G Ninja
source /strider_ws/install/setup.bash

# Run unit tests (no Gazebo required for pure C++20 libraries)
colcon test && colcon test-result --verbose

# Launch full autonomy stack (Gazebo + RViz2 + ESKF + Map + Traversability + Planner + Mission)
ros2 launch strider_mission sim_with_autonomy.launch.py
```
For headless CI/batch runs:
```bash
ros2 launch strider_mission sim_with_autonomy.launch.py headless:=true rviz:=false
```

### 4. Send Autonomous Goals (Second Terminal Inside Container)
```bash
source /opt/ros/jazzy/setup.bash
source /strider_ws/install/setup.bash

# Example: climb onto the loading platform center
ros2 topic pub --once /mission/goal strider_msgs/msg/MissionGoal \
  "{goal_id: 'platform_center', target_pose: {header: {frame_id: 'odom'}, pose: {position: {x: 12.6, y: 0.0}, orientation: {w: 1.0}}}, max_speed_mps: 0.55, prefer_safe_terrain: true}"

# Example: send home directly from the platform (autonomously exits via the ramp)
ros2 topic pub --once /mission/goal strider_msgs/msg/MissionGoal \
  "{goal_id: 'home', target_pose: {header: {frame_id: 'odom'}, pose: {position: {x: 0.0, y: 0.0}, orientation: {w: 1.0}}}, max_speed_mps: 0.55, prefer_safe_terrain: true}"

# Monitor mission FSM state & estimator health
ros2 topic echo /mission/status
ros2 topic echo /estimator/health
```
*(`goal_id` is purely a label for logs/status — reusing or changing it always triggers a fresh goal attempt.)*

### 5. Inject Deterministic Faults On Demand
```bash
# Inject foot slip (fault_type: 1=foot_slip, 2=imu_gyro_drift, 3=lidar_dropout, 4=depth_dropout)
ros2 service call /fault_injector/inject strider_msgs/srv/InjectFault \
  "{fault_type: 1, enable: true, magnitude: 0.8, duration_sec: 5.0, seed: 42}"

# Clear all active faults
ros2 service call /fault_injector/clear strider_msgs/srv/ClearFaults "{}"
```

### 6. Run the Automated Headless Acceptance Suite
```bash
PYTHONPATH="/strider_ws/install/strider_tests/lib/strider_tests:${PYTHONPATH:-}" \
  python3 /strider_ws/install/strider_tests/lib/strider_tests/run_acceptance.py
```

---

## Documentation
- [Architecture & Dataflow](docs/architecture.md)
- [Simulation World & Robot Design](docs/m1_simulation_design.md)
- [Fault Injection Engine](docs/m2_fault_injection.md)
- [ESKF State Estimator Math](docs/m3_state_estimator.md)
- [2.5D Elevation Map & SVD Traversability](docs/m4_perception.md)
- [A\* Planner, Local Controller & Mission FSM](docs/m5_planning_and_mission.md)
- [Automated Acceptance Report](docs/acceptance_report.md)

## Known Limitations & Future Upgrades
- **Rigid-stance simulation model:** the quadruped URDF uses fixed legs driven by `VelocityControl` for autonomy-brain verification; articulated 12-DOF leg IK / stair-climbing gait physics are intentionally out of scope on `main`.
- **Stretch upgrades:** LiDAR scan-matching / `GTSAM` factor-graph backend for long-horizon drift removal, real handheld RealSense D435i + IMU `rosbag2` replay, and an optional ONNX Runtime semantic hazard layer (wet floors, thin cables).
