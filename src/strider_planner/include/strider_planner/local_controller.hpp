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

#ifndef STRIDER_PLANNER__LOCAL_CONTROLLER_HPP_
#define STRIDER_PLANNER__LOCAL_CONTROLLER_HPP_

#include "strider_planner/astar_planner.hpp"

#include <cstdint>
#include <vector>

namespace strider::planner {

/// Planar robot pose.
struct Pose2D {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

/// Planar velocity command.
struct Twist2D {
  double vx{0.0};
  double wz{0.0};
};

/// Parameters for the DWB-style rollout local trajectory controller.
struct LocalControllerConfig {
  double max_vx_mps{0.55};
  double max_wz_rps{0.90};
  int vx_samples{6};
  int wz_samples{11};

  double rollout_horizon_sec{1.0};
  double rollout_dt_sec{0.10};

  double lookahead_dist_m{1.2};
  double goal_tolerance_m{0.35};
  int8_t lethal_cost{90};

  double backup_speed_mps{0.25};
  double backup_check_dist_m{0.95};

  // Cost weights
  double path_weight{2.5};
  double heading_weight{1.2};
  double terrain_weight{0.03};
  double speed_weight{0.6};
  double smoothness_weight{0.25};
};

/// Control decision returned at each control tick.
struct ControlOutput {
  Twist2D cmd{};
  bool blocked{false};
  bool goal_reached{false};
};

/**
 * @brief Pure C++20 DWB-style dynamic trajectory rollout controller.
 *
 * Samples (vx, wz) arcs, rejects trajectories colliding with lethal costmap
 * cells (including moving obstacles), and selects the lowest-cost safe arc
 * balancing path tracking, heading alignment, terrain risk, speed, and smoothness.
 */
class LocalController {
 public:
  explicit LocalController(const LocalControllerConfig& config = {});

  ControlOutput compute_command(const Pose2D& pose, const Twist2D& prev_cmd,
                                const std::vector<Point2D>& path, const Costmap2D& costmap) const;

  /// Compute a slow straight-back recovery command if the rear corridor is known safe.
  ControlOutput compute_backup_command(const Pose2D& pose, const Costmap2D& costmap) const;

 private:
  static double wrap_angle(double angle_rad);
  Point2D select_lookahead(const Pose2D& pose, const std::vector<Point2D>& path) const;

  LocalControllerConfig config_{};
};

}  // namespace strider::planner

#endif  // STRIDER_PLANNER__LOCAL_CONTROLLER_HPP_
