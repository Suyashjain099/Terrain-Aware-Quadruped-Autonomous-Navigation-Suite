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

#include "strider_planner/local_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace strider::planner {

LocalController::LocalController(const LocalControllerConfig& config) : config_(config) {}

double LocalController::wrap_angle(double angle_rad) {
  return std::atan2(std::sin(angle_rad), std::cos(angle_rad));
}

Point2D LocalController::select_lookahead(const Pose2D& pose,
                                          const std::vector<Point2D>& path) const {
  double best_dist = std::numeric_limits<double>::max();
  std::size_t nearest_idx = 0;
  for (std::size_t i = 0; i < path.size(); ++i) {
    const double d = std::hypot(path[i].x - pose.x, path[i].y - pose.y);
    if (d < best_dist) {
      best_dist = d;
      nearest_idx = i;
    }
  }

  for (std::size_t i = nearest_idx; i < path.size(); ++i) {
    if (std::hypot(path[i].x - pose.x, path[i].y - pose.y) >= config_.lookahead_dist_m) {
      return path[i];
    }
  }
  return path.back();
}

ControlOutput LocalController::compute_command(const Pose2D& pose, const Twist2D& prev_cmd,
                                               const std::vector<Point2D>& path,
                                               const Costmap2D& costmap) const {
  ControlOutput out;
  if (path.empty()) {
    out.blocked = true;
    return out;
  }

  const double dist_to_goal = std::hypot(path.back().x - pose.x, path.back().y - pose.y);
  if (dist_to_goal <= config_.goal_tolerance_m) {
    out.goal_reached = true;
    return out;
  }

  const Point2D target = select_lookahead(pose, path);
  const double target_bearing = std::atan2(target.y - pose.y, target.x - pose.x);
  const double heading_err = wrap_angle(target_bearing - pose.yaw);

  // If facing strongly away from target, rotate safely in place first
  if (std::abs(heading_err) > 1.15) {
    out.cmd.vx = 0.0;
    out.cmd.wz = std::clamp(heading_err * 1.1, -config_.max_wz_rps, config_.max_wz_rps);
    return out;
  }

  const int steps = std::max(
      1, static_cast<int>(std::round(config_.rollout_horizon_sec / config_.rollout_dt_sec)));
  const int nv = std::max(1, config_.vx_samples);
  const int nw = std::max(1, config_.wz_samples);

  const int start_ix =
      (costmap.resolution > 0.0)
          ? static_cast<int>(std::floor((pose.x - costmap.origin_x) / costmap.resolution))
          : -1;
  const int start_iy =
      (costmap.resolution > 0.0)
          ? static_cast<int>(std::floor((pose.y - costmap.origin_y) / costmap.resolution))
          : -1;

  double best_score = std::numeric_limits<double>::infinity();
  bool found_safe = false;

  for (int iv = 0; iv < nv; ++iv) {
    const double vx =
        (nv == 1) ? config_.max_vx_mps
                  : (static_cast<double>(iv + 1) / static_cast<double>(nv)) * config_.max_vx_mps;
    for (int iw = 0; iw < nw; ++iw) {
      const double alpha =
          (nw == 1) ? 0.0 : (2.0 * static_cast<double>(iw) / static_cast<double>(nw - 1)) - 1.0;
      const double wz = alpha * config_.max_wz_rps;

      double x = pose.x;
      double y = pose.y;
      double yaw = pose.yaw;
      double terrain_sum = 0.0;
      bool collides = false;
      bool left_start_cell = false;

      for (int s = 0; s < steps; ++s) {
        x += vx * std::cos(yaw) * config_.rollout_dt_sec;
        y += vx * std::sin(yaw) * config_.rollout_dt_sec;
        yaw = wrap_angle(yaw + wz * config_.rollout_dt_sec);

        if (costmap.width > 0 && costmap.height > 0 && costmap.resolution > 0.0) {
          const int ix = static_cast<int>(std::floor((x - costmap.origin_x) / costmap.resolution));
          const int iy = static_cast<int>(std::floor((y - costmap.origin_y) / costmap.resolution));
          // Skip the robot's own starting cell only while exiting toward free space ahead
          if (ix == start_ix && iy == start_iy) {
            continue;
          }
          left_start_cell = true;
          if (costmap.in_bounds(ix, iy)) {
            const int8_t c = costmap.at(ix, iy);
            if (c >= config_.lethal_cost) {
              collides = true;
              break;
            }
            if (c > 0) {
              terrain_sum += static_cast<double>(c);
            }
          }
        }
      }

      // If the rollout never even exited a lethal start cell, treat it as blocked
      if (!collides && !left_start_cell && costmap.width > 0 && costmap.height > 0 &&
          costmap.in_bounds(start_ix, start_iy) &&
          costmap.at(start_ix, start_iy) >= config_.lethal_cost) {
        collides = true;
      }

      if (collides) {
        continue;
      }

      const double end_dist = std::hypot(target.x - x, target.y - y);
      const double end_heading = std::abs(wrap_angle(std::atan2(target.y - y, target.x - x) - yaw));
      const double speed_pen = config_.max_vx_mps - vx;
      const double smooth_pen = std::abs(vx - prev_cmd.vx) + 0.5 * std::abs(wz - prev_cmd.wz);

      const double score = config_.path_weight * end_dist + config_.heading_weight * end_heading +
                           config_.terrain_weight * (terrain_sum / static_cast<double>(steps)) +
                           config_.speed_weight * speed_pen +
                           config_.smoothness_weight * smooth_pen;

      if (score < best_score) {
        best_score = score;
        out.cmd = {vx, wz};
        found_safe = true;
      }
    }
  }

  if (!found_safe) {
    out.blocked = true;
    out.cmd = {0.0, 0.0};
  }
  return out;
}

ControlOutput LocalController::compute_backup_command(const Pose2D& pose,
                                                      const Costmap2D& costmap) const {
  ControlOutput out;
  if (costmap.width == 0 || costmap.height == 0 || costmap.resolution <= 0.0) {
    out.blocked = true;
    return out;
  }

  const double back_x = -std::cos(pose.yaw);
  const double back_y = -std::sin(pose.yaw);
  const double right_x = std::sin(pose.yaw);
  const double right_y = -std::cos(pose.yaw);

  // Sample rear footprint corridor (center + lateral edges) over known, non-lethal cells only
  // so the robot never reverses blindly into an obstacle or off the loading platform.
  constexpr double kLateralOffsets[] = {-0.22, 0.0, 0.22};
  const double start_dist = 0.35;
  const double max_dist = std::max(start_dist, config_.backup_check_dist_m);
  const double step_dist = 0.20;

  for (double d = start_dist; d <= max_dist + 1e-6; d += step_dist) {
    for (const double lat : kLateralOffsets) {
      const double x = pose.x + d * back_x + lat * right_x;
      const double y = pose.y + d * back_y + lat * right_y;
      const int ix = static_cast<int>(std::floor((x - costmap.origin_x) / costmap.resolution));
      const int iy = static_cast<int>(std::floor((y - costmap.origin_y) / costmap.resolution));
      if (!costmap.in_bounds(ix, iy)) {
        out.blocked = true;
        return out;
      }
      const int8_t c = costmap.at(ix, iy);
      if (c < 0 || c >= config_.lethal_cost) {
        out.blocked = true;
        return out;
      }
    }
  }

  out.cmd = {-std::abs(config_.backup_speed_mps), 0.0};
  out.blocked = false;
  return out;
}

}  // namespace strider::planner
