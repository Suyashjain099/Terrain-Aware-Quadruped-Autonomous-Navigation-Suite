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

#include "strider_traversability/traversability_analyzer.hpp"

#include <Eigen/Core>
#include <Eigen/SVD>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>

namespace strider::traversability {

TraversabilityAnalyzer::TraversabilityAnalyzer(const TraversabilityConfig& config)
    : config_(config) {}

TraversabilitySummary TraversabilityAnalyzer::analyze(
    const std::vector<InputCell>& input, std::size_t nx, std::size_t ny,
    std::vector<TraversabilityCell>& output) const {
  const auto t_start = std::chrono::steady_clock::now();

  const std::size_t total = nx * ny;
  output.assign(total, TraversabilityCell{});

  TraversabilitySummary stats;
  stats.total_cells = static_cast<uint32_t>(total);
  if (input.size() != total || total == 0) {
    stats.unknown_cells = stats.total_cells;
    return stats;
  }

  // Pre-filter isolated 1-cell height spikes/dips (e.g. stale blind-spot specks on a smooth ramp)
  // while preserving multi-cell features (pipes, curbs, stairs, blocks) and tall obstacles.
  std::vector<float> eff_heights(total, 0.0F);
  for (std::size_t i = 0; i < total; ++i) {
    eff_heights[i] = input[i].height;
  }

  if (config_.enable_outlier_filter && config_.outlier_height_threshold_m > 0.0) {
    const double thresh = config_.outlier_height_threshold_m;
    const double support_tol = 0.5 * thresh;
    std::array<float, 8> nb_heights{};

    for (std::size_t iy = 0; iy < ny; ++iy) {
      for (std::size_t ix = 0; ix < nx; ++ix) {
        const std::size_t idx = iy * nx + ix;
        const InputCell& center = input[idx];
        if (!center.valid) {
          continue;
        }
        const double center_obs =
            std::max(0.0, static_cast<double>(center.max_height - center.height));
        if (center_obs > config_.max_obstacle_height_m) {
          continue;
        }

        std::size_t nb_count = 0;
        const int min_x = std::max(0, static_cast<int>(ix) - 1);
        const int max_x = std::min(static_cast<int>(nx) - 1, static_cast<int>(ix) + 1);
        const int min_y = std::max(0, static_cast<int>(iy) - 1);
        const int max_y = std::min(static_cast<int>(ny) - 1, static_cast<int>(iy) + 1);

        for (int nyi = min_y; nyi <= max_y; ++nyi) {
          for (int nxi = min_x; nxi <= max_x; ++nxi) {
            if (nxi == static_cast<int>(ix) && nyi == static_cast<int>(iy)) {
              continue;
            }
            const InputCell& nb =
                input[static_cast<std::size_t>(nyi) * nx + static_cast<std::size_t>(nxi)];
            if (!nb.valid) {
              continue;
            }
            const double nb_obs = std::max(0.0, static_cast<double>(nb.max_height - nb.height));
            if (nb_obs > config_.max_obstacle_height_m) {
              continue;
            }
            nb_heights[nb_count++] = nb.height;
          }
        }

        if (nb_count < config_.outlier_min_neighbors) {
          continue;
        }

        std::sort(nb_heights.begin(), nb_heights.begin() + static_cast<std::ptrdiff_t>(nb_count));
        const float median =
            (nb_count % 2 == 1)
                ? nb_heights[nb_count / 2]
                : 0.5F * (nb_heights[(nb_count / 2) - 1] + nb_heights[nb_count / 2]);

        if (std::abs(static_cast<double>(center.height - median)) <= thresh) {
          continue;
        }

        std::size_t agree_with_median = 0;
        std::size_t agree_with_center = 0;
        for (std::size_t k = 0; k < nb_count; ++k) {
          if (std::abs(static_cast<double>(nb_heights[k] - median)) <= thresh) {
            ++agree_with_median;
          }
          if (std::abs(static_cast<double>(nb_heights[k] - center.height)) <= support_tol) {
            ++agree_with_center;
          }
        }

        if (agree_with_median >= config_.outlier_min_neighbors && agree_with_center == 0) {
          eff_heights[idx] = median;
        }
      }
    }
  }

  const int r = std::max(1, config_.neighbor_radius);
  const std::size_t max_window = static_cast<std::size_t>((2 * r + 1) * (2 * r + 1));
  Eigen::MatrixX3d pts(static_cast<Eigen::Index>(max_window), 3);

  double slope_sum = 0.0;
  double roughness_sum = 0.0;
  uint32_t known_count = 0;

  for (std::size_t iy = 0; iy < ny; ++iy) {
    for (std::size_t ix = 0; ix < nx; ++ix) {
      const std::size_t idx = iy * nx + ix;
      const InputCell& center = input[idx];
      TraversabilityCell& out = output[idx];

      if (!center.valid) {
        ++stats.unknown_cells;
        continue;
      }

      // Check vertical obstacle / overhang clearance first
      const double obs_height =
          std::max(0.0, static_cast<double>(center.max_height - center.height));
      out.clearance_obstacle_m = static_cast<float>(obs_height);

      if (obs_height > config_.max_obstacle_height_m) {
        out.classification = CellClass::kUntraversable;
        out.cost = 100;
        ++stats.untraversable_cells;
        continue;
      }

      // Drop-off shadow detector: when standing on a raised platform, the vertical wall shadows
      // the floor right past the rim, leaving an UNKNOWN strip between high ground (0.70 m) and
      // low floor (0.00 m). Mark the rim cell untraversable if any ray crosses unknown cells to
      // significantly lower ground at a steeper-than-walkable slope.
      if (config_.enable_cliff_detection && config_.cliff_shadow_search_cells > 0) {
        static constexpr std::array<int, 8> kRayDx = {1, -1, 0, 0, 1, 1, -1, -1};
        static constexpr std::array<int, 8> kRayDy = {0, 0, 1, -1, 1, -1, 1, -1};
        const float ch = eff_heights[idx];
        bool is_cliff_rim = false;

        for (std::size_t dir = 0; dir < 8 && !is_cliff_rim; ++dir) {
          bool saw_unknown = false;
          const double step_len =
              std::hypot(static_cast<double>(kRayDx[dir]), static_cast<double>(kRayDy[dir])) *
              std::max(1e-3, config_.resolution_m);
          for (int step = 1; step <= config_.cliff_shadow_search_cells; ++step) {
            const int rx = static_cast<int>(ix) + step * kRayDx[dir];
            const int ry = static_cast<int>(iy) + step * kRayDy[dir];
            if (rx < 0 || ry < 0 || rx >= static_cast<int>(nx) || ry >= static_cast<int>(ny)) {
              break;
            }
            const std::size_t ridx =
                static_cast<std::size_t>(ry) * nx + static_cast<std::size_t>(rx);
            if (!input[ridx].valid) {
              saw_unknown = true;
              continue;
            }
            if (!saw_unknown) {
              // Immediate neighbor is observed; normal step-height check handles adjacent drops.
              break;
            }
            const double drop = static_cast<double>(ch - eff_heights[ridx]);
            const double dist = static_cast<double>(step) * step_len;
            if (drop >= config_.cliff_drop_threshold_m &&
                (drop / dist) >= config_.cliff_min_slope) {
              out.step_height_m = static_cast<float>(drop);
              stats.max_step_height_m = std::max(stats.max_step_height_m, out.step_height_m);
              is_cliff_rim = true;
            }
            break;
          }
        }

        if (is_cliff_rim) {
          out.classification = CellClass::kUntraversable;
          out.cost = 100;
          ++stats.untraversable_cells;
          continue;
        }
      }

      // Gather valid neighborhood points for SVD plane fit & step-height check
      std::size_t count = 0;
      double max_step = 0.0;
      const int min_x = std::max(0, static_cast<int>(ix) - r);
      const int max_x = std::min(static_cast<int>(nx) - 1, static_cast<int>(ix) + r);
      const int min_y = std::max(0, static_cast<int>(iy) - r);
      const int max_y = std::min(static_cast<int>(ny) - 1, static_cast<int>(iy) + r);

      const float center_h = eff_heights[idx];

      for (int nyi = min_y; nyi <= max_y; ++nyi) {
        for (int nxi = min_x; nxi <= max_x; ++nxi) {
          const std::size_t nb_idx =
              static_cast<std::size_t>(nyi) * nx + static_cast<std::size_t>(nxi);
          const InputCell& nb = input[nb_idx];
          if (!nb.valid) {
            continue;
          }
          const float nb_h = eff_heights[nb_idx];
          pts(static_cast<Eigen::Index>(count), 0) = nb.x;
          pts(static_cast<Eigen::Index>(count), 1) = nb.y;
          pts(static_cast<Eigen::Index>(count), 2) = nb_h;
          if (std::abs(nxi - static_cast<int>(ix)) + std::abs(nyi - static_cast<int>(iy)) == 1) {
            max_step = std::max(max_step, std::abs(static_cast<double>(nb_h - center_h)));
          }
          ++count;
        }
      }

      if (count < config_.min_neighbors) {
        ++stats.unknown_cells;
        continue;
      }

      // Fit local plane via SVD on centered neighborhood points
      const auto active = pts.topRows(static_cast<Eigen::Index>(count));
      const Eigen::RowVector3d centroid = active.colwise().mean();
      const Eigen::MatrixX3d centered = active.rowwise() - centroid;
      const Eigen::JacobiSVD<Eigen::MatrixX3d> svd(centered, Eigen::ComputeThinV);
      const Eigen::Vector3d sv = svd.singularValues();
      // Reject degenerate (collinear) neighborhoods from a single LiDAR ring on a slope;
      // the plane normal is unobservable and would otherwise produce phantom 90-deg walls.
      if (sv(0) < 1e-6 || sv(1) < 0.05 * sv(0)) {
        ++stats.unknown_cells;
        continue;
      }
      Eigen::Vector3d normal = svd.matrixV().col(2);
      if (normal.z() < 0.0) {
        normal = -normal;
      }

      const double slope = std::acos(std::clamp(normal.z(), -1.0, 1.0));
      const Eigen::VectorXd residuals = centered * normal;
      const double roughness = std::sqrt(residuals.squaredNorm() / static_cast<double>(count));

      out.slope_rad = static_cast<float>(slope);
      out.roughness_m = static_cast<float>(roughness);
      out.step_height_m = static_cast<float>(max_step);

      slope_sum += slope;
      roughness_sum += roughness;
      ++known_count;
      stats.max_slope_rad = std::max(stats.max_slope_rad, out.slope_rad);
      stats.max_step_height_m = std::max(stats.max_step_height_m, out.step_height_m);

      // Classify and assign OccupancyGrid cost [0..100]
      if (slope >= config_.max_slope_rad || max_step >= config_.max_step_m ||
          roughness >= config_.max_roughness_m) {
        out.classification = CellClass::kUntraversable;
        out.cost = 100;
        ++stats.untraversable_cells;
      } else if (slope > config_.max_safe_slope_rad || max_step > config_.max_safe_step_m ||
                 roughness > config_.max_safe_roughness_m) {
        out.classification = CellClass::kCaution;
        const double s_ratio = (slope - config_.max_safe_slope_rad) /
                               std::max(1e-6, config_.max_slope_rad - config_.max_safe_slope_rad);
        const double st_ratio = (max_step - config_.max_safe_step_m) /
                                std::max(1e-6, config_.max_step_m - config_.max_safe_step_m);
        const double r_ratio =
            (roughness - config_.max_safe_roughness_m) /
            std::max(1e-6, config_.max_roughness_m - config_.max_safe_roughness_m);
        const double severity = std::clamp(std::max({s_ratio, st_ratio, r_ratio}), 0.0, 1.0);
        out.cost = static_cast<int8_t>(35 + static_cast<int>(std::round(45.0 * severity)));
        ++stats.caution_cells;
      } else {
        out.classification = CellClass::kSafe;
        const double s_ratio = slope / std::max(1e-6, config_.max_safe_slope_rad);
        const double r_ratio = roughness / std::max(1e-6, config_.max_safe_roughness_m);
        const double mild = std::clamp(std::max(s_ratio, r_ratio), 0.0, 1.0);
        out.cost = static_cast<int8_t>(std::round(25.0 * mild));
        ++stats.safe_cells;
      }
    }
  }

  if (known_count > 0) {
    stats.safe_ratio = static_cast<float>(stats.safe_cells) / static_cast<float>(known_count);
    stats.mean_slope_rad = static_cast<float>(slope_sum / static_cast<double>(known_count));
    stats.mean_roughness_m = static_cast<float>(roughness_sum / static_cast<double>(known_count));
  }

  const auto t_end = std::chrono::steady_clock::now();
  stats.compute_time_ms = std::chrono::duration<float, std::milli>(t_end - t_start).count();
  return stats;
}

}  // namespace strider::traversability
