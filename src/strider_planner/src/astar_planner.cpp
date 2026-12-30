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

#include "strider_planner/astar_planner.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <queue>

namespace strider::planner {

namespace {

struct QueueNode {
  int idx{0};
  double f{0.0};
  bool operator>(const QueueNode& other) const {
    return f > other.f;
  }
};

constexpr std::array<int, 8> kDx = {1, -1, 0, 0, 1, 1, -1, -1};
constexpr std::array<int, 8> kDy = {0, 0, 1, -1, 1, -1, 1, -1};
constexpr std::array<double, 8> kStepDist = {1.0,     1.0,     1.0,     1.0,
                                             M_SQRT2, M_SQRT2, M_SQRT2, M_SQRT2};

}  // namespace

AStarPlanner::AStarPlanner(const AStarConfig& config) : config_(config) {}

double AStarPlanner::heuristic(int x0, int y0, int x1, int y1) {
  const double dx = std::abs(static_cast<double>(x1 - x0));
  const double dy = std::abs(static_cast<double>(y1 - y0));
  // Octile distance (admissible for 8-connected grid)
  return (dx + dy) + (M_SQRT2 - 2.0) * std::min(dx, dy);
}

bool AStarPlanner::world_to_grid(const Costmap2D& map, const Point2D& p, int& ix, int& iy) const {
  ix = static_cast<int>(std::floor((p.x - map.origin_x) / map.resolution));
  iy = static_cast<int>(std::floor((p.y - map.origin_y) / map.resolution));
  return map.in_bounds(ix, iy);
}

Point2D AStarPlanner::grid_to_world(const Costmap2D& map, int ix, int iy) const {
  return {
      map.origin_x + (static_cast<double>(ix) + 0.5) * map.resolution,
      map.origin_y + (static_cast<double>(iy) + 0.5) * map.resolution,
  };
}

std::vector<int8_t> AStarPlanner::inflate_costmap(const Costmap2D& map) const {
  std::vector<int8_t> inflated = map.data;
  if (config_.inflation_radius_m <= 0.0) {
    return inflated;
  }

  // Exact Euclidean cell radius avoids ceil() doubling small inflation margins,
  // plus a soft clearance ring that centers paths inside corridors and ramps.
  const double r_cells = config_.inflation_radius_m / map.resolution;
  const double soft_r_cells = r_cells + 2.5;
  const int loop_r = std::max(1, static_cast<int>(std::ceil(soft_r_cells)));
  const int w = static_cast<int>(map.width);
  const int h = static_cast<int>(map.height);
  const double r2 = r_cells * r_cells;
  const double sr2 = soft_r_cells * soft_r_cells;

  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      if (map.data[static_cast<std::size_t>(y * w + x)] < config_.lethal_cost) {
        continue;
      }
      const int min_y = std::max(0, y - loop_r);
      const int max_y = std::min(h - 1, y + loop_r);
      const int min_x = std::max(0, x - loop_r);
      const int max_x = std::min(w - 1, x + loop_r);

      for (int ny = min_y; ny <= max_y; ++ny) {
        for (int nx = min_x; nx <= max_x; ++nx) {
          const double d2 = static_cast<double>((nx - x) * (nx - x) + (ny - y) * (ny - y));
          if (d2 <= r2) {
            auto& cell = inflated[static_cast<std::size_t>(ny * w + nx)];
            cell = std::max(cell, config_.lethal_cost);
          } else if (d2 <= sr2) {
            const double dist = std::sqrt(d2);
            const double frac = 1.0 - (dist - r_cells) / (soft_r_cells - r_cells);
            const auto soft_cost =
                static_cast<int8_t>(std::round(75.0 * std::clamp(frac, 0.0, 1.0)));
            auto& cell = inflated[static_cast<std::size_t>(ny * w + nx)];
            if (cell < soft_cost) {
              cell = soft_cost;
            }
          }
        }
      }
    }
  }
  return inflated;
}

PlanResult AStarPlanner::plan(const Costmap2D& map, const Point2D& start,
                              const Point2D& goal) const {
  const auto t_start = std::chrono::steady_clock::now();
  PlanResult result;

  const std::size_t total = map.width * map.height;
  if (total == 0 || map.data.size() != total || map.resolution <= 0.0) {
    return result;
  }

  int sx = 0;
  int sy = 0;
  if (!world_to_grid(map, start, sx, sy)) {
    return result;
  }

  int gx = 0;
  int gy = 0;
  if (!world_to_grid(map, goal, gx, gy)) {
    // Goal lies outside the local rolling costmap -> clamp to border cell along goal ray
    gx = std::clamp(gx, 0, static_cast<int>(map.width) - 1);
    gy = std::clamp(gy, 0, static_cast<int>(map.height) - 1);
    result.partial = true;
  }
  const int orig_gx = gx;
  const int orig_gy = gy;

  const std::vector<int8_t> inflated = inflate_costmap(map);
  const int w = static_cast<int>(map.width);

  auto is_raw_lethal = [&](int ix, int iy) {
    const int8_t c = map.data[static_cast<std::size_t>(iy * w + ix)];
    return c >= config_.lethal_cost;
  };

  auto is_blocked = [&](int ix, int iy) {
    const int8_t c = inflated[static_cast<std::size_t>(iy * w + ix)];
    if (c < 0) {
      return !config_.allow_unknown;
    }
    return c >= config_.lethal_cost;
  };

  // Never trap the robot if drift or a dynamic obstacle pinches its start cell:
  // allow escaping through inflated-only cells (within 3 cells) at heavy cost so
  // the robot can step cleanly back into open space instead of latching SAFE_STOP.
  const int start_idx = sy * w + sx;
  const int goal_idx = gy * w + gx;
  bool start_in_inflation = is_blocked(sx, sy);
  if (!start_in_inflation) {
    int blocked_nb = 0;
    for (std::size_t k = 0; k < 8; ++k) {
      const int nx = sx + kDx[k];
      const int ny = sy + kDy[k];
      if (!map.in_bounds(nx, ny) || is_blocked(nx, ny)) {
        ++blocked_nb;
      }
    }
    start_in_inflation = (blocked_nb >= 6);
  }

  if (is_blocked(gx, gy)) {
    // Search a ring around the goal for the nearest free cell (wider for partial border goals)
    const int max_rad = result.partial ? 10 : 2;
    bool found = false;
    double best_d2 = std::numeric_limits<double>::max();
    for (int rad = 1; rad <= max_rad && !found; ++rad) {
      for (int dy = -rad; dy <= rad; ++dy) {
        for (int dx = -rad; dx <= rad; ++dx) {
          const int nx = gx + dx;
          const int ny = gy + dy;
          if (!map.in_bounds(nx, ny) || is_blocked(nx, ny)) {
            continue;
          }
          const Point2D wp = grid_to_world(map, nx, ny);
          const double d2 = (wp.x - goal.x) * (wp.x - goal.x) + (wp.y - goal.y) * (wp.y - goal.y);
          if (d2 < best_d2) {
            best_d2 = d2;
            gx = nx;
            gy = ny;
            found = true;
          }
        }
      }
    }
    if (!found) {
      return result;
    }
  }

  const int target_idx = gy * w + gx;
  constexpr double kInf = std::numeric_limits<double>::infinity();
  std::vector<double> g_score(total, kInf);
  std::vector<int> parent(total, -1);
  std::vector<uint8_t> closed(total, 0);
  std::priority_queue<QueueNode, std::vector<QueueNode>, std::greater<QueueNode>> open;

  g_score[static_cast<std::size_t>(start_idx)] = 0.0;
  open.push({start_idx, heuristic(sx, sy, gx, gy)});

  bool reached = false;
  while (!open.empty()) {
    const QueueNode cur = open.top();
    open.pop();

    if (closed[static_cast<std::size_t>(cur.idx)] != 0) {
      continue;
    }
    closed[static_cast<std::size_t>(cur.idx)] = 1;
    ++result.expanded_nodes;

    if (cur.idx == target_idx) {
      reached = true;
      break;
    }

    const int cx = cur.idx % w;
    const int cy = cur.idx / w;
    const double cur_g = g_score[static_cast<std::size_t>(cur.idx)];

    for (std::size_t k = 0; k < 8; ++k) {
      const int nx = cx + kDx[k];
      const int ny = cy + kDy[k];
      if (!map.in_bounds(nx, ny)) {
        continue;
      }
      const int n_idx = ny * w + nx;
      if (closed[static_cast<std::size_t>(n_idx)] != 0) {
        continue;
      }
      if (n_idx != start_idx) {
        if (is_blocked(nx, ny)) {
          // Only allow exiting through inflated-only cells when escaping a pinched start pose
          const bool escaping = start_in_inflation && !is_raw_lethal(nx, ny) &&
                                (std::abs(nx - sx) <= 3 && std::abs(ny - sy) <= 3);
          if (!escaping) {
            continue;
          }
        }
        // Prevent squeezing diagonally through 1-cell cracks between adjacent lethal walls/cliffs
        if (kDx[k] != 0 && kDy[k] != 0 &&
            (is_blocked(cx + kDx[k], cy) || is_blocked(cx, cy + kDy[k]))) {
          const bool escaping = start_in_inflation &&
                                !is_raw_lethal(cx + kDx[k], cy) &&
                                !is_raw_lethal(cx, cy + kDy[k]) &&
                                (std::abs(nx - sx) <= 3 && std::abs(ny - sy) <= 3);
          if (!escaping) {
            continue;
          }
        }
      }

      const int8_t raw_cost = inflated[static_cast<std::size_t>(n_idx)];
      double eff_cost = (raw_cost < 0) ? static_cast<double>(config_.unknown_cost)
                                       : static_cast<double>(raw_cost);
      if (is_blocked(nx, ny)) {
        eff_cost = 100.0;
      }
      const double terrain_mult = 1.0 + config_.risk_weight * (eff_cost / 100.0);
      const double tentative_g = cur_g + kStepDist[k] * terrain_mult;

      if (tentative_g < g_score[static_cast<std::size_t>(n_idx)]) {
        g_score[static_cast<std::size_t>(n_idx)] = tentative_g;
        parent[static_cast<std::size_t>(n_idx)] = cur.idx;
        open.push({n_idx, tentative_g + heuristic(nx, ny, gx, gy)});
      }
    }
  }

  const auto t_end = std::chrono::steady_clock::now();
  result.compute_time_ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();

  if (!reached && goal_idx >= 0) {
    return result;
  }

  // Reconstruct start -> goal path
  std::vector<Point2D> rev_path;
  int trace = target_idx;
  while (trace != -1) {
    const int tx = trace % w;
    const int ty = trace / w;
    rev_path.push_back(grid_to_world(map, tx, ty));
    if (trace == start_idx) {
      break;
    }
    trace = parent[static_cast<std::size_t>(trace)];
  }
  std::reverse(rev_path.begin(), rev_path.end());

  // Preserve exact continuous goal coordinates so LocalController and MissionFsm agree
  // on goal_tolerance_m (avoids stalling ~0.40 m away when cell center is < 0.35 m away).
  if (!result.partial && !rev_path.empty() && gx == orig_gx && gy == orig_gy) {
    rev_path.back() = goal;
  }

  result.success = !rev_path.empty();
  result.path = std::move(rev_path);
  result.total_cost = g_score[static_cast<std::size_t>(target_idx)];
  return result;
}

}  // namespace strider::planner
