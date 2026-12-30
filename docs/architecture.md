# `strider_ws` System Architecture

## End-to-End Autonomy Pipeline
Every core autonomy package is split cleanly into a **pure C++20 library** (zero ROS dependencies, directly unit-tested with `GTest`) and a **thin ROS 2 Jazzy wrapper node**. No off-the-shelf `Nav2` is used for core autonomy algorithms.

```mermaid
flowchart LR
    subgraph Sim["Simulation & Fault Harness"]
        GZ["Gazebo Harmonic\n(warehouse.sdf + strider.urdf)"]
        FI["strider_fault_injector\n(Deterministic slip/drift/dropouts)"]
    end

    subgraph Est["State Estimation"]
        ESKF["strider_state_estimator\n(15-DOF ESKF + Mahalanobis Gate)"]
    end

    subgraph Perc["3D Terrain Perception"]
        EM["strider_elevation_map\n(2D Ring Buffer + 1D Kalman)"]
        TR["strider_traversability\n(SVD Slope, Roughness, Step, Clearance)"]
    end

    subgraph Plan["Planning & Control"]
        PL["strider_planner\n(Risk-Aware A* + DWB Rollout)"]
        MS["strider_mission\n(Lifecycle Node + 6-State FSM)"]
    end

    subgraph Eval["Verification (Eval Only)"]
        TEST["strider_tests\n(ATE/RPE, p99 Latency, Report)"]
    end

    GZ -->|"/imu/data_raw\n/lidar/points\n/camera/depth/image_raw"| FI
    GZ -.->|"/ground_truth/odom\n(synth leg_odom ONLY)"| FI
    GZ -.->|"/ground_truth/odom\n(eval ONLY)"| TEST

    FI -->|"/imu/data (BEST_EFFORT)\n/leg_odom (RELIABLE)"| ESKF
    FI -->|"/lidar/points_faulted\n(BEST_EFFORT)"| EM

    ESKF -->|"/state_estimator/odom\nTF: odom → base_footprint"| EM
    ESKF -->|"/estimator/health"| MS
    ESKF -->|"/state_estimator/odom"| PL
    ESKF -->|"/state_estimator/odom"| MS
    ESKF -.-> TEST

    EM -->|"/elevation_map/grid"| TR
    TR -->|"/traversability/costmap\n/traversability/stats"| PL
    TR -.-> TEST

    PL -->|"/planner/cmd_vel\n/planner/path_blocked"| MS
    PL -->|"/planner/latency_ms"| TEST
    MS -->|"/mission/active_goal\n/mission/enable"| PL
    MS -->|"/cmd_vel (safety-gated)"| GZ
```

## QoS Discipline
| Stream Category | Reliability | Topics |
|---|---|---|
| High-rate sensors | `BEST_EFFORT` (`SensorDataQoS`) | `/imu/data_raw`, `/imu/data`, `/lidar/points`, `/lidar/points_faulted`, `/camera/depth/*` |
| State, maps & commands | `RELIABLE` | `/leg_odom`, `/state_estimator/odom`, `/estimator/health`, `/elevation_map/grid`, `/traversability/costmap`, `/planner/path`, `/cmd_vel`, `/mission/*` |
| Fault injection services | `RELIABLE` | `/fault_injector/inject`, `/fault_injector/clear` |

## Key Production Design Decisions
- **Pure C++20 libraries:** `fault_engine`, `strider_eskf`, `elevation_map_lib`, `traversability_lib`, `strider_planner_lib`, and `mission_fsm_lib` compile and pass `GTest` with zero ROS 2 or Gazebo runtime.
- **Ground-truth isolation:** `/ground_truth/odom` is never subscribed to by the estimator, mapper, planner, or mission node.
- **Self-filter & obstacle decay:** `elevation_map_node` filters returns inside `0.60 m` (robot body) and beyond `6.0 m` (far-range tilt lever arm), and decays `max_height` (`0.6 m/s`) so moving workers never leave permanent ghost walls.
- **Deterministic fault replay:** Per-channel `std::mt19937_64` PRNGs let tests reproduce exact slip, gyro drift, and dropout sequences from fixed seeds.
- **Safety-gated actuation:** `strider_mission` (`rclcpp_lifecycle::LifecycleNode`) is the single publisher to `/cmd_vel`, latching zero velocity during `WAITING_OBSTACLE`, `REPLANNING`, `DEGRADED_UNCERTAINTY`, and `SAFE_STOP`.

## Milestone Docs
- [M1 — Simulation Design](m1_simulation_design.md)
- [M2 — Fault Injection](m2_fault_injection.md)
- [M3 — ESKF State Estimator](m3_state_estimator.md)
- [M4 — Elevation Map & Traversability](m4_perception.md)
- [M5 — Planning & Mission Manager](m5_planning_and_mission.md)
- [M6 — Acceptance Benchmark Report](acceptance_report.md)
