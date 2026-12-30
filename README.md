# `strider_ws` — Terrain-Aware Autonomous Navigation & Fault-Tested Simulation Suite

Industry-grade **C++20 / ROS 2 Jazzy / Gazebo Harmonic** autonomy stack for a quadruped robot operating in an industrial warehouse — built **without off-the-shelf `Nav2`** for the core algorithms, and stress-tested against deterministic sensor faults.

> Designed to showcase production robotics engineering: pure C++20 algorithm libraries decoupled from ROS 2, unit testing (`GTest`), integration testing (`launch_testing`), Lifecycle safety FSM, QoS discipline, CI, and honest automated benchmarking.

## Architecture
Every core autonomy package is split cleanly into two layers:
1. **Pure C++20 Library** (`include/<pkg>/`, `src/`) — **zero ROS dependencies**, `Eigen3`-based math, directly unit-testable with `GTest`.
2. **Thin ROS 2 Wrapper Node** (`src/<pkg>_node.cpp`) — subscriptions/publications, `tf2`, parameters, QoS (`BEST_EFFORT` sensors / `RELIABLE` state & commands), timers, and `rclcpp_lifecycle`.

Full Mermaid architecture diagram and design trade-offs: [docs/architecture.md](docs/architecture.md).

## Workspace Layout
```text
strider_ws/
├── .devcontainer/             # VS Code Dev Container config
├── .github/workflows/         # CI: clang-format, colcon build & test
├── docker/                    # Reproducible Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic image
├── docs/                      # Architecture, math notes (M1–M5), acceptance benchmark report
└── src/
    ├── strider_msgs/          # Custom msgs/srvs (TraversabilityStats, EstimatorHealth, FaultEvent, Mission*)
    ├── strider_sim/           # Warehouse SDF (ramp, stairs, racks, debris, moving worker) + quadruped URDF
    ├── strider_fault_injector/# Deterministic C++20 fault injection (slip, gyro drift, LiDAR/depth dropouts)
    ├── strider_state_estimator/# 15-DOF ESKF (Eigen3) with Mahalanobis foot-slip gating & yaw fusion
    ├── strider_elevation_map/ # 2D ring-buffer probabilistic 2.5D height grid (1D Kalman + obstacle decay)
    ├── strider_traversability/# Eigen SVD slope, roughness, step-height & clearance costmap
    ├── strider_planner/       # Risk-aware 8-connected A* + DWB local rollout controller
    ├── strider_mission/       # ROS 2 Lifecycle Node + 6-state safety FSM (single gated /cmd_vel)
    └── strider_tests/         # Headless 5-scenario acceptance runner & Markdown report generator
```

## Quick Start (Arch Linux Host + NVIDIA + Podman)
*(Do **not** install ROS 2 from the AUR — keep the Arch host minimal.)*

1. **One-time host GUI/GPU setup (Arch Linux):**
   ```bash
   sudo pacman -S --needed nvidia-container-toolkit xorg-xhost
   sudo nvidia-ctk cdi generate --output=/etc/cdi/nvidia.yaml
   xhost +local:
   ```
2. **Build & enter the Ubuntu 24.04 container:**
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
   > The `CYCLONEDDS_URI` setting keeps ROS 2 discovery on loopback instead of
   > flooding the host's Wi-Fi with DDS multicast, which is important when the
   > laptop is using a phone hotspot.
3. **Build, test, & launch full autonomy (inside container):**
   ```bash
   colcon build && source install/setup.bash
   colcon test && colcon test-result --verbose
   ros2 launch strider_mission sim_with_autonomy.launch.py
   ```
   *(Open `src/strider_sim/rviz/strider_autonomy.rviz` in RViz2 for `Fixed Frame: odom`, live costmap, elevation map, and planned green A\* path.)*
4. **Send an autonomous goal (Terminal 2 inside container):**
   ```bash
   source /strider_ws/install/setup.bash
   ros2 topic pub --once /mission/goal strider_msgs/msg/MissionGoal \
     "{goal_id: 'zone_b', target_pose: {header: {frame_id: 'odom'}, pose: {position: {x: 3.5, y: 0.0}, orientation: {w: 1.0}}}, max_speed_mps: 0.55, prefer_safe_terrain: true}"
   ```
5. **Run the headless 5-scenario acceptance benchmark:**
   ```bash
   PYTHONPATH="/strider_ws/install/strider_tests/lib/strider_tests:${PYTHONPATH:-}" \
     python3 /strider_ws/install/strider_tests/lib/strider_tests/run_acceptance.py
   ```

## Latest Measured Benchmark Highlights
See full auto-generated report: [docs/acceptance_report.md](docs/acceptance_report.md).
- **`flat_corridor`:** **PASS** — `ATE RMSE = 0.149 m`, `RPE RMSE = 0.017 m`, `p99 planning latency = 0.84 ms`
- **All clean navigation scenarios:** `ATE RMSE = 0.149–0.171 m`, `RPE RMSE = 0.005–0.017 m`, `p99 latency = 0.84–2.98 ms` *(target `< 50 ms`)*
- **`slip_fault`:** ESKF detected & rejected **`833` injected slip outliers**; also highlighted the real-world need for `ZUPT` / LiDAR-inertial anchoring during prolonged slip blackouts (planned stretch upgrade!).

## Milestones
- [x] **M0** — Environment & Repo Scaffold
- [x] **M1** — Simulation World & Robot (`strider_msgs`, `strider_sim`)
- [x] **M2** — Fault Injection & Baseline Motion (`strider_fault_injector`)
- [x] **M3** — State Estimator (`strider_state_estimator`)
- [x] **M4** — Elevation Map & Traversability (`strider_elevation_map`, `strider_traversability`)
- [x] **M5** — Planner & Mission Manager (`strider_planner`, `strider_mission`)
- [x] **M6** — Automated Acceptance Suite & Docs (`strider_tests`, `docs/`)

## Optional Stretch Upgrades
- Add `ZUPT` (zero-velocity update) & `GTSAM` factor-graph backend for drift-free localization under prolonged foot-slip blackouts.
- Replay a real handheld `rosbag2` (Intel RealSense D435i + IMU on stairs/ramps).
- Add a lightweight Python → **ONNX Runtime** semantic hazard layer (wet/slippery floors, cables).
- ARM64 / Jetson CPU-limited Docker benchmark.
