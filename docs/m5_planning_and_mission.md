# M5 — Traversability-Aware Planning & Safety Mission Manager

## 1. Global Planner (`strider_planner::AStarPlanner`)
Pure C++20 8-connected A\* over the traversability costmap:
- Inflates lethal obstacles (`cost >= 90`) by `inflation_radius_m` (`0.35 m`).
- Edge cost: `step_dist * (1.0 + risk_weight * (cell_cost / 100.0))`, so the planner automatically prefers the flat floor & gentle ramp over rough debris and completely blocks stairs/walls/workers.
- Handles goals outside the rolling `12 m × 12 m` map via **frontier partial paths**.
- Logs exact planning time to `/planner/latency_ms` for M6's **p99 latency** benchmark.

## 2. Local Dynamic Controller (`strider_planner::LocalController`)
DWB-style velocity rollout over `(vx, wz)` candidate arcs:
- Hard collision check against the live costmap (reacts to moving workers!).
- Scores safe arcs on path tracking, heading alignment, terrain cost, speed, and smoothness.
- Outputs `blocked = true` and zero velocity if all forward arcs are blocked.

## 3. Mission Manager (`strider_mission`)
A C++20 **ROS 2 Lifecycle Node** wrapping a pure C++20 safety Finite State Machine:
- `IDLE` → `NAVIGATING` → `WAITING_OBSTACLE` (waits 3 s for moving workers) → `REPLANNING` (retries up to 5×) → `SAFE_STOP` (latched zero velocity).
- Active foot slip / consecutive ESKF rejections trigger `DEGRADED_UNCERTAINTY` (pauses safely, resumes on recovery, escalates to `SAFE_STOP` after timeout).
- Single safety-gated `/cmd_vel` publisher ensures zero stray motion when deactivated or stopped.

## Sending an Autonomous Goal
```bash
ros2 topic pub --once /mission/goal strider_msgs/msg/MissionGoal \
  "{goal_id: 'zone_b', target_pose: {header: {frame_id: 'odom'}, pose: {position: {x: 6.0, y: 0.0}, orientation: {w: 1.0}}}, max_speed_mps: 0.5, prefer_safe_terrain: true}"
```
