// Copyright 2026 strider_ws authors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef STRIDER_PLANNER__ASTAR_PLANNER_HPP_
#define STRIDER_PLANNER__ASTAR_PLANNER_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

namespace strider::planner {

/// 2D point in world/odom coordinates (meters).
struct Point2D {
  double x{0.0};
  double y{0.0};
};

/// Row-major 2D traversability costmap view decoupled from ROS messages.
struct Costmap2D {
  std::size_t width{0};
  std::size_t height{0};
  double resolution{0.20};
  double origin_x{0.0};
  double origin_y{0.0};
  std::vector<int8_t> data;  ///< -1 unknown, 0..99 traversable, 100 blocked

  bool in_bounds(int ix, int iy) const {
    return ix >= 0 && iy >= 0 && static_cast<std::size_t>(ix) < width &&
           static_cast<std::size_t>(iy) < height;
  }

  int8_t at(int ix, int iy) const {
    return data[static_cast<std::size_t>(iy) * width + static_cast<std::size_t>(ix)];
  }
};

/// Tuning parameters for traversability-aware A*.
struct AStarConfig {
  int8_t lethal_cost{90};    ///< Cells >= lethal_cost are treated as blocked
  int32_t unknown_cost{18};  ///< Penalty encourages staying on observed safe ground (allows >127)
  double risk_weight{4.0};   ///< Balances terrain risk vs. geometric path length
  double inflation_radius_m{0.35};
  bool allow_unknown{true};
};

/// Output returned by AStarPlanner::plan().
struct PlanResult {
  bool success{false};
  bool partial{false};
  std::vector<Point2D> path;
  double total_cost{0.0};
  double compute_time_ms{0.0};
  std::size_t expanded_nodes{0};
};

/**
 * @brief Pure C++20 traversability-aware 8-connected A* global planner.
 *
 * Inflates lethal obstacles by the robot footprint radius, penalizes high-cost
 * terrain (rough debris, steep slopes), avoids untraversable cells (stairs,
 * walls, workers), and gracefully produces partial frontier paths when a goal
 * lies outside the local rolling costmap.
 */
class AStarPlanner {
 public:
  explicit AStarPlanner(const AStarConfig& config = {});

  PlanResult plan(const Costmap2D& map, const Point2D& start, const Point2D& goal) const;

  const AStarConfig& config() const {
    return config_;
  }

 private:
  static double heuristic(int x0, int y0, int x1, int y1);
  bool world_to_grid(const Costmap2D& map, const Point2D& p, int& ix, int& iy) const;
  Point2D grid_to_world(const Costmap2D& map, int ix, int iy) const;
  std::vector<int8_t> inflate_costmap(const Costmap2D& map) const;

  AStarConfig config_{};
};

}  // namespace strider::planner

#endif  // STRIDER_PLANNER__ASTAR_PLANNER_HPP_
