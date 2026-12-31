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

#ifndef STRIDER_TRAVERSABILITY__TRAVERSABILITY_ANALYZER_HPP_
#define STRIDER_TRAVERSABILITY__TRAVERSABILITY_ANALYZER_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

namespace strider::traversability {

/// Walkability class assigned to each cell of the elevation grid.
enum class CellClass : uint8_t {
  kUnknown = 0,
  kSafe = 1,
  kCaution = 2,
  kUntraversable = 3,
};

/// Input cell representation (decoupled from ROS and strider_elevation_map headers).
struct InputCell {
  float x{0.0F};
  float y{0.0F};
  float height{0.0F};
  float variance{1.0F};
  float max_height{0.0F};
  bool valid{false};
};

/// Per-cell traversability analysis output.
struct TraversabilityCell {
  CellClass classification{CellClass::kUnknown};
  int8_t cost{-1};  ///< -1 = unknown, 0..100 = OccupancyGrid cost
  float slope_rad{0.0F};
  float roughness_m{0.0F};
  float step_height_m{0.0F};
  float clearance_obstacle_m{0.0F};
};

/// Aggregate summary metrics over one analyzed grid.
struct TraversabilitySummary {
  uint32_t total_cells{0};
  uint32_t safe_cells{0};
  uint32_t caution_cells{0};
  uint32_t untraversable_cells{0};
  uint32_t unknown_cells{0};
  float safe_ratio{0.0F};
  float mean_slope_rad{0.0F};
  float max_slope_rad{0.0F};
  float mean_roughness_m{0.0F};
  float max_step_height_m{0.0F};
  float compute_time_ms{0.0F};
};

/// Physical thresholds tuning safe / caution / untraversable boundaries.
struct TraversabilityConfig {
  int neighbor_radius{1};  ///< 1 => 3x3 window
  std::size_t min_neighbors{4};

  double max_safe_slope_rad{0.24};  ///< ~13.8 deg (9.9 deg warehouse ramp passes safe!)
  double max_slope_rad{0.35};       ///< ~20.0 deg (21.3 deg stairs blocked!)

  double max_safe_roughness_m{0.03};
  double max_roughness_m{0.08};

  double max_safe_step_m{0.08};  ///< Ramp cell-to-cell ~0.035 m passes safe
  double max_step_m{0.14};       ///< Stairs 0.175 m risers blocked!

  double max_obstacle_height_m{0.30};  ///< Walls, racks, workers -> blocked

  bool enable_outlier_filter{true};         ///< 3x3 despeckle filter for isolated 1-cell spikes
  double outlier_height_threshold_m{0.10};  ///< Min |center - neighbor_median| to flag spike/dip
  std::size_t outlier_min_neighbors{5};     ///< Min valid 8-neighbors agreeing with local surface

  bool enable_cliff_detection{true};    ///< Detect sheer drop-offs across LiDAR shadow gaps
  int cliff_shadow_search_cells{10};    ///< Max ray steps (~2.0 m @ 0.20 m) across unknown shadow
  double cliff_drop_threshold_m{0.25};  ///< Min downward drop to classify rim as untraversable
  double cliff_min_slope{0.36};         ///< Min drop/distance (~19.8 deg; ignores 9.9 deg ramps)
  double resolution_m{0.20};            ///< Grid resolution used for drop/distance slope check
};

/**
 * @brief Pure C++20 geometric traversability analyzer using Eigen SVD plane fitting.
 *
 * Computes local slope, plane-fit roughness, max step height, and vertical
 * obstacle clearance over a 2.5D elevation grid with zero ROS dependencies.
 */
class TraversabilityAnalyzer {
 public:
  explicit TraversabilityAnalyzer(const TraversabilityConfig& config = {});

  /// Analyze an (nx x ny) row-major elevation grid into pre-allocated output vector.
  TraversabilitySummary analyze(const std::vector<InputCell>& input, std::size_t nx, std::size_t ny,
                                std::vector<TraversabilityCell>& output) const;

 private:
  TraversabilityConfig config_{};
};

}  // namespace strider::traversability

#endif  // STRIDER_TRAVERSABILITY__TRAVERSABILITY_ANALYZER_HPP_
