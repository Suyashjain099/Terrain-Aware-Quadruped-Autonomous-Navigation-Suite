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
#include "strider_planner/local_controller.hpp"

#include <algorithm>
#include <gtest/gtest.h>
#include <vector>

using strider::planner::AStarConfig;
using strider::planner::AStarPlanner;
using strider::planner::Costmap2D;
using strider::planner::LocalController;
using strider::planner::LocalControllerConfig;
using strider::planner::Point2D;

namespace {

Costmap2D make_flat_costmap(std::size_t w, std::size_t h, double res = 0.25) {
  Costmap2D map;
  map.width = w;
  map.height = h;
  map.resolution = res;
  map.origin_x = 0.0;
  map.origin_y = 0.0;
  map.data.assign(w * h, 0);
  return map;
}

}  // namespace

TEST(AStarPlannerTest, FindsPathAroundWallBarrier) {
  auto map = make_flat_costmap(20, 20, 0.25);
  // Vertical wall at x = 10 leaving gap at top (y >= 16)
  for (std::size_t y = 0; y < 15; ++y) {
    map.data[y * map.width + 10] = 100;
  }

  AStarConfig cfg;
  cfg.inflation_radius_m = 0.25;
  AStarPlanner planner(cfg);
  const auto res = planner.plan(map, {0.5, 1.0}, {4.5, 1.0});

  ASSERT_TRUE(res.success);
  EXPECT_FALSE(res.partial);
  EXPECT_GT(res.path.size(), 10U);
  for (const auto& pt : res.path) {
    const int ix = static_cast<int>(pt.x / map.resolution);
    const int iy = static_cast<int>(pt.y / map.resolution);
    EXPECT_LT(map.at(ix, iy), cfg.lethal_cost);
  }
}

TEST(AStarPlannerTest, PrefersSafeTerrainOverHighCostDebris) {
  auto map = make_flat_costmap(24, 16, 0.25);
  // Place a high-cost debris band right across the center y in [5, 10]
  for (std::size_t y = 5; y <= 10; ++y) {
    for (std::size_t x = 6; x <= 16; ++x) {
      map.data[y * map.width + x] = 80;
    }
  }

  AStarConfig cfg;
  cfg.inflation_radius_m = 0.0;
  cfg.risk_weight = 6.0;
  AStarPlanner planner(cfg);
  const auto res = planner.plan(map, {0.5, 2.0}, {5.5, 2.0});

  ASSERT_TRUE(res.success);
  int high_cost_hits = 0;
  for (const auto& pt : res.path) {
    const int ix = static_cast<int>(pt.x / map.resolution);
    const int iy = static_cast<int>(pt.y / map.resolution);
    if (map.at(ix, iy) >= 80) {
      ++high_cost_hits;
    }
  }
  EXPECT_EQ(high_cost_hits, 0);
}

TEST(AStarPlannerTest, ReturnsFailureWhenBoxedIn) {
  auto map = make_flat_costmap(12, 12, 0.25);
  for (std::size_t x = 0; x < 12; ++x) {
    map.data[6 * map.width + x] = 100;
  }
  AStarPlanner planner;
  const auto res = planner.plan(map, {1.0, 0.5}, {1.0, 2.5});
  EXPECT_FALSE(res.success);
}

TEST(AStarPlannerTest, EscapesInflatedStartCell) {
  auto map = make_flat_costmap(20, 20, 0.25);
  // Wall at x = 4 leaves cell x = 5 raw-free but inside the inflated border
  for (std::size_t y = 0; y < 20; ++y) {
    map.data[y * map.width + 4] = 100;
  }
  AStarConfig cfg;
  cfg.inflation_radius_m = 0.50;
  AStarPlanner planner(cfg);
  const auto res = planner.plan(map, {1.3, 2.5}, {4.0, 2.5});
  ASSERT_TRUE(res.success);
  EXPECT_GT(res.path.size(), 2U);
}

TEST(AStarPlannerTest, EndsAtExactGoalCoordinates) {
  auto map = make_flat_costmap(20, 20, 0.25);
  AStarConfig cfg;
  cfg.inflation_radius_m = 0.0;
  AStarPlanner planner(cfg);
  const Point2D exact_goal{3.47, 2.02};  // Off-center inside cell (13, 8)
  const auto res = planner.plan(map, {0.5, 2.0}, exact_goal);
  ASSERT_TRUE(res.success);
  EXPECT_DOUBLE_EQ(res.path.back().x, exact_goal.x);
  EXPECT_DOUBLE_EQ(res.path.back().y, exact_goal.y);
}

TEST(AStarPlannerTest, DoesNotCutDiagonalWallCorners) {
  auto map = make_flat_costmap(10, 10, 0.25);
  // Diagonal barrier sealing the upper-right quadrant (no orthogonal opening)
  map.data[4 * map.width + 5] = 100;
  map.data[5 * map.width + 4] = 100;
  AStarConfig cfg;
  cfg.inflation_radius_m = 0.0;
  AStarPlanner planner(cfg);
  // Starting inside the sealed corner (4, 4) vs (5, 5) with wall sealing perimeter
  for (std::size_t i = 0; i < 10; ++i) {
    if (i < 5) {
      map.data[5 * map.width + i] = 100;
    } else {
      map.data[4 * map.width + i] = 100;
    }
  }
  const auto res = planner.plan(map, {0.5, 0.5}, {2.0, 2.0});
  EXPECT_FALSE(res.success);
}

TEST(LocalControllerTest, TracksPathDetectsBlockedAndGoalReached) {
  auto map = make_flat_costmap(20, 20, 0.25);
  LocalControllerConfig cfg;
  cfg.goal_tolerance_m = 0.35;
  LocalController ctrl(cfg);

  const std::vector<Point2D> path = {{0.5, 0.5}, {1.5, 0.5}, {2.5, 0.5}};
  const auto go = ctrl.compute_command({0.5, 0.5, 0.0}, {}, path, map);
  EXPECT_FALSE(go.blocked);
  EXPECT_FALSE(go.goal_reached);
  EXPECT_GT(go.cmd.vx, 0.1);

  const auto done = ctrl.compute_command({2.4, 0.5, 0.0}, go.cmd, path, map);
  EXPECT_TRUE(done.goal_reached);

  // Completely surround the robot with lethal obstacles -> must report blocked
  std::fill(map.data.begin(), map.data.end(), static_cast<int8_t>(100));
  const auto blocked = ctrl.compute_command({0.5, 0.5, 0.0}, go.cmd, path, map);
  EXPECT_TRUE(blocked.blocked);
  EXPECT_DOUBLE_EQ(blocked.cmd.vx, 0.0);
}

TEST(LocalControllerTest, BackupRecoveryChecksRearClearanceAndUnknowns) {
  auto map = make_flat_costmap(20, 20, 0.25);
  LocalControllerConfig cfg;
  cfg.backup_speed_mps = 0.25;
  cfg.backup_check_dist_m = 0.95;
  LocalController ctrl(cfg);

  // Clear flat corridor behind (3.0, 2.5) facing +X
  const auto ok = ctrl.compute_backup_command({3.0, 2.5, 0.0}, map);
  EXPECT_FALSE(ok.blocked);
  EXPECT_DOUBLE_EQ(ok.cmd.vx, -0.25);
  EXPECT_DOUBLE_EQ(ok.cmd.wz, 0.0);

  // Lethal cell behind robot blocks backup
  map.data[10 * map.width + 9] = 100;  // x ~ 2.375 (0.625 m behind 3.0)
  const auto hit = ctrl.compute_backup_command({3.0, 2.5, 0.0}, map);
  EXPECT_TRUE(hit.blocked);
  EXPECT_DOUBLE_EQ(hit.cmd.vx, 0.0);

  // Unknown cell (e.g. unobserved cliff edge) behind robot also blocks backup
  map.data[10 * map.width + 9] = -1;
  const auto unk = ctrl.compute_backup_command({3.0, 2.5, 0.0}, map);
  EXPECT_TRUE(unk.blocked);
  EXPECT_DOUBLE_EQ(unk.cmd.vx, 0.0);
}
