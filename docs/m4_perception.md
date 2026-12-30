# M4 — 2.5D Elevation Map & Traversability Analysis

## 1. Robot-Centric Probabilistic Elevation Map (`strider_elevation_map`)
Instead of copying a large grid every time the robot moves, `ElevationMap` stores a `60 × 60` (`12 m × 12 m @ 0.20 m`) **2D ring buffer**:
- Cells are addressed modulo `(nx, ny)`. When the robot shifts, **only the newly exposed rows/columns are cleared**.
- Each cell stores `(mean, variance, max_height)` updated by a **1D recursive Kalman filter** combining sensor noise and the robot's pose Z uncertainty.
- Points rising more than `0.35 m` above the local ground mean update `max_height` without corrupting the floor mean (so walls and workers stay flagged as obstacles!).

## 2. Geometric Traversability Analyzer (`strider_traversability`)
For every valid cell, `TraversabilityAnalyzer` inspects its `3×3` neighborhood:
1. **Clearance check:** If `max_height - height > 0.30 m` → immediately **`kUntraversable` (`cost = 100`)**.
2. **SVD plane fit:** Centers the neighbor points, runs `Eigen::JacobiSVD`, and takes the smallest singular vector `n = V.col(2)` as the surface normal:
   - **Slope:** $\theta = \arccos(n_z)$
   - **Roughness:** RMS distance of neighbor points to the fitted plane
3. **Max step height:** Largest `|z_neighbor - z_center|` inside the `3×3` window.

### Default Warehouse Grading
| Terrain | Slope / Step | Class | OccupancyGrid Cost |
|---|---|---|---|
| Flat concrete | `~0°` / `0.00 m` | `kSafe` | `0–5` |
| Walkable ramp | `~9.9°` / `0.035 m` | `kSafe` | `~18–25` |
| Rough debris | Moderate bump | `kCaution` | `35–80` |
| Steep stairs | `~21.3°` / `0.175 m` risers | `kUntraversable` | `100` |
| Wall / rack / worker | `max_height - height > 0.30 m` | `kUntraversable` | `100` |

## Topics
- `/lidar/points_faulted` → `elevation_map_node` → `/elevation_map/grid` (`PointCloud2`: `x, y, z, variance, max_height`)
- `/elevation_map/grid` → `traversability_node` → `/traversability/costmap` (`nav_msgs/OccupancyGrid`) + `/traversability/stats` (`strider_msgs/TraversabilityStats`)
