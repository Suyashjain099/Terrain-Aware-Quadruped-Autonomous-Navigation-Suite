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

#ifndef STRIDER_ELEVATION_MAP__ELEVATION_MAP_HPP_
#define STRIDER_ELEVATION_MAP__ELEVATION_MAP_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

namespace strider::elevation_map {

/// Configuration for the robot-centric probabilistic 2.5D elevation grid.
struct ElevationMapConfig {
  double size_x_m{12.0};
  double size_y_m{12.0};
  double resolution_m{0.20};

  double min_rel_height_m{-0.8};  ///< Reject hits far below robot base
  double max_rel_height_m{1.6};   ///< Ignore ceiling / overhead far above robot

  double measurement_var_m2{0.0025};         ///< (0.05 m)^2 sensor noise
  double min_var_m2{0.0004};                 ///< Lower clamp on cell variance
  double max_var_m2{0.25};                   ///< Upper clamp on cell variance
  double obstacle_height_margin_m{0.35};     ///< Above ground mean -> vertical obstacle
  double obstacle_decay_mps{0.6};            ///< Decays dynamic-obstacle ghosts over time
  double process_noise_var_per_sec{0.0005};  ///< Variance growth rate (aging)
};

/// Single probabilistic elevation cell.
struct ElevationCell {
  float mean{0.0F};
  float variance{1.0F};
  float max_height{0.0F};
  bool valid{false};
  uint32_t sample_count{0};
};

/**
 * @brief Robot-centric 2.5D probabilistic elevation map using a 2D ring buffer.
 *
 * Zero ROS dependencies. Uses recursive 1D Kalman updates per cell and wraps
 * cell indices modulo grid dimensions so scrolling clears only newly exposed
 * rows/columns with zero memory copying and zero hot-loop heap allocation.
 */
class ElevationMap {
 public:
  explicit ElevationMap(const ElevationMapConfig& config = {});

  /// Clear all cells and center the map at (center_x, center_y).
  void reset(double center_x = 0.0, double center_y = 0.0);

  /// Scroll the ring buffer to stay centered on (center_x, center_y).
  void move_center(double center_x, double center_y);

  /// Integrate a single 3D point in the map/odom frame with pose Z variance.
  /// Returns true if the point fell inside the map and updated a cell.
  bool integrate_point(double x, double y, double z, double robot_z, double pose_z_var_m2 = 0.0);

  /// Grow cell variance over time so stale observations decay gracefully.
  void age(double dt_sec);

  // Grid metadata
  std::size_t size_x() const {
    return nx_;
  }
  std::size_t size_y() const {
    return ny_;
  }
  double resolution() const {
    return config_.resolution_m;
  }
  double origin_x() const;
  double origin_y() const;
  double center_x() const {
    return (static_cast<double>(center_ix_) + 0.5) * config_.resolution_m;
  }
  double center_y() const {
    return (static_cast<double>(center_iy_) + 0.5) * config_.resolution_m;
  }

  /// Read cell at logical grid index (ix in [0, nx), iy in [0, ny)).
  const ElevationCell& at_grid(std::size_t ix, std::size_t iy) const;

  /// Mutable cell access for unit tests / downstream fusion.
  ElevationCell& at_grid_mut(std::size_t ix, std::size_t iy);

  /// Convert logical grid index (ix, iy) to cell center coordinates in world/odom frame.
  void grid_to_world(std::size_t ix, std::size_t iy, double& wx, double& wy) const;

  /// Look up a cell by world/odom coordinates; returns nullptr if out of bounds.
  const ElevationCell* at_world(double wx, double wy) const;

 private:
  std::size_t wrap_index(int64_t world_idx, std::size_t size) const;
  std::size_t flat_index(int64_t world_ix, int64_t world_iy) const;
  void clear_column(int64_t world_ix);
  void clear_row(int64_t world_iy);
  int64_t world_to_index(double coord) const;

  ElevationMapConfig config_{};
  std::size_t nx_{0};
  std::size_t ny_{0};
  int64_t center_ix_{0};
  int64_t center_iy_{0};
  bool initialized_{false};
  std::vector<ElevationCell> cells_;
};

}  // namespace strider::elevation_map

#endif  // STRIDER_ELEVATION_MAP__ELEVATION_MAP_HPP_
