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

#include <cmath>
#include <gtest/gtest.h>
#include <vector>

using strider::traversability::CellClass;
using strider::traversability::InputCell;
using strider::traversability::TraversabilityAnalyzer;
using strider::traversability::TraversabilityCell;
using strider::traversability::TraversabilityConfig;

namespace {

std::vector<InputCell> make_grid(std::size_t nx, std::size_t ny, double res) {
  std::vector<InputCell> grid(nx * ny);
  for (std::size_t iy = 0; iy < ny; ++iy) {
    for (std::size_t ix = 0; ix < nx; ++ix) {
      auto& c = grid[iy * nx + ix];
      c.x = static_cast<float>(ix * res);
      c.y = static_cast<float>(iy * res);
      c.height = 0.0F;
      c.max_height = 0.0F;
      c.variance = 0.002F;
      c.valid = true;
    }
  }
  return grid;
}

}  // namespace

TEST(TraversabilityTest, FlatFloorIsSafe) {
  constexpr std::size_t kN = 10;
  auto grid = make_grid(kN, kN, 0.2);
  std::vector<TraversabilityCell> out;

  TraversabilityAnalyzer analyzer;
  const auto stats = analyzer.analyze(grid, kN, kN, out);

  const auto& center = out[5 * kN + 5];
  EXPECT_EQ(center.classification, CellClass::kSafe);
  EXPECT_NEAR(center.slope_rad, 0.0F, 1e-4F);
  EXPECT_NEAR(center.roughness_m, 0.0F, 1e-4F);
  EXPECT_EQ(center.cost, 0);
  EXPECT_FLOAT_EQ(stats.safe_ratio, 1.0F);
}

TEST(TraversabilityTest, GentleWarehouseRampIsWalkable) {
  constexpr std::size_t kN = 12;
  constexpr double kRes = 0.2;
  const double ramp_slope = std::atan2(0.70, 4.0);  // ~9.93 deg (matches warehouse.sdf)
  auto grid = make_grid(kN, kN, kRes);
  for (auto& c : grid) {
    const float h = static_cast<float>(c.x * std::tan(ramp_slope));
    c.height = h;
    c.max_height = h;
  }

  std::vector<TraversabilityCell> out;
  TraversabilityAnalyzer analyzer;
  analyzer.analyze(grid, kN, kN, out);

  const auto& center = out[6 * kN + 6];
  EXPECT_EQ(center.classification, CellClass::kSafe);
  EXPECT_NEAR(center.slope_rad, static_cast<float>(ramp_slope), 0.02F);
  EXPECT_LT(center.cost, 30);
}

TEST(TraversabilityTest, SteepStairsAreBlocked) {
  constexpr std::size_t kN = 10;
  constexpr double kRes = 0.2;
  auto grid = make_grid(kN, kN, kRes);
  // 0.175 m riser every 2 cells (0.40 m run), matching warehouse.sdf stairs
  for (std::size_t iy = 0; iy < kN; ++iy) {
    for (std::size_t ix = 0; ix < kN; ++ix) {
      const float step_h = static_cast<float>((ix / 2) * 0.175);
      auto& c = grid[iy * kN + ix];
      c.height = step_h;
      c.max_height = step_h;
    }
  }

  std::vector<TraversabilityCell> out;
  TraversabilityAnalyzer analyzer;
  analyzer.analyze(grid, kN, kN, out);

  // Cell right at a stair riser edge must be untraversable
  const auto& edge = out[5 * kN + 4];
  EXPECT_EQ(edge.classification, CellClass::kUntraversable);
  EXPECT_EQ(edge.cost, 100);
}

TEST(TraversabilityTest, TallVerticalObstacleIsBlocked) {
  constexpr std::size_t kN = 8;
  auto grid = make_grid(kN, kN, 0.2);
  grid[4 * kN + 4].max_height = 1.2F;  // Worker or wall above ground

  std::vector<TraversabilityCell> out;
  TraversabilityAnalyzer analyzer;
  analyzer.analyze(grid, kN, kN, out);

  EXPECT_EQ(out[4 * kN + 4].classification, CellClass::kUntraversable);
  EXPECT_EQ(out[4 * kN + 4].cost, 100);
}

TEST(TraversabilityTest, UnobservedCellsRemainUnknown) {
  constexpr std::size_t kN = 6;
  auto grid = make_grid(kN, kN, 0.2);
  grid[2 * kN + 2].valid = false;

  std::vector<TraversabilityCell> out;
  TraversabilityAnalyzer analyzer;
  const auto stats = analyzer.analyze(grid, kN, kN, out);

  EXPECT_EQ(out[2 * kN + 2].classification, CellClass::kUnknown);
  EXPECT_EQ(out[2 * kN + 2].cost, -1);
  EXPECT_EQ(stats.unknown_cells, 1U);
}

TEST(TraversabilityTest, CollinearRingIsUnknownNotPhantomWall) {
  constexpr std::size_t kN = 7;
  auto grid = make_grid(kN, kN, 0.2);
  for (auto& c : grid) {
    c.valid = false;
  }
  // Single horizontal LiDAR ring line (constant X, varying Y)
  for (std::size_t iy = 0; iy < kN; ++iy) {
    auto& c = grid[iy * kN + 3];
    c.valid = true;
    c.height = 0.4F;
    c.max_height = 0.4F;
  }

  std::vector<TraversabilityCell> out;
  TraversabilityConfig cfg;
  cfg.min_neighbors = 3;  // Ensure SVD planarity check runs on the 3 collinear points
  TraversabilityAnalyzer analyzer(cfg);
  analyzer.analyze(grid, kN, kN, out);

  EXPECT_EQ(out[3 * kN + 3].classification, CellClass::kUnknown);
}

TEST(TraversabilityTest, FiltersIsolatedSpikeOnSmoothRamp) {
  constexpr std::size_t kN = 12;
  constexpr double kRes = 0.2;
  const double ramp_slope = std::atan2(0.70, 4.0);
  auto grid = make_grid(kN, kN, kRes);
  for (auto& c : grid) {
    const float h = static_cast<float>(c.x * std::tan(ramp_slope));
    c.height = h;
    c.max_height = h;
  }
  // Inject a single stale blind-spot spike right in the middle of the ramp
  const std::size_t spike_idx = 6 * kN + 6;
  grid[spike_idx].height += 0.37F;
  grid[spike_idx].max_height = grid[spike_idx].height;

  std::vector<TraversabilityCell> out;
  TraversabilityAnalyzer analyzer;
  analyzer.analyze(grid, kN, kN, out);

  EXPECT_EQ(out[spike_idx].classification, CellClass::kSafe);
  EXPECT_LT(out[spike_idx].cost, 30);
}

TEST(TraversabilityTest, FiltersIsolatedDipOnFlatFloor) {
  constexpr std::size_t kN = 10;
  auto grid = make_grid(kN, kN, 0.2);
  const std::size_t dip_idx = 5 * kN + 5;
  grid[dip_idx].height = -0.20F;
  grid[dip_idx].max_height = -0.20F;

  std::vector<TraversabilityCell> out;
  TraversabilityAnalyzer analyzer;
  analyzer.analyze(grid, kN, kN, out);

  EXPECT_EQ(out[dip_idx].classification, CellClass::kSafe);
  EXPECT_EQ(out[dip_idx].cost, 0);
}

TEST(TraversabilityTest, PreservesThinLinearPipeObstacle) {
  constexpr std::size_t kN = 10;
  auto grid = make_grid(kN, kN, 0.2);
  // 1-cell-wide, 5-cell-long 0.18 m conduit pipe (mimics cable_1 in warehouse.sdf)
  for (std::size_t ix = 2; ix <= 6; ++ix) {
    auto& c = grid[5 * kN + ix];
    c.height = 0.18F;
    c.max_height = 0.18F;
  }

  std::vector<TraversabilityCell> out;
  TraversabilityAnalyzer analyzer;
  analyzer.analyze(grid, kN, kN, out);

  EXPECT_EQ(out[5 * kN + 4].classification, CellClass::kUntraversable);
  EXPECT_EQ(out[5 * kN + 4].cost, 100);
}

TEST(TraversabilityTest, BlocksPlatformCliffAcrossShadowGap) {
  constexpr std::size_t kNx = 16;
  constexpr std::size_t kNy = 10;
  constexpr double kRes = 0.20;
  auto grid = make_grid(kNx, kNy, kRes);
  for (std::size_t iy = 0; iy < kNy; ++iy) {
    for (std::size_t ix = 0; ix < kNx; ++ix) {
      auto& c = grid[iy * kNx + ix];
      if (ix <= 5) {
        c.height = 0.70F;  // Raised loading platform
        c.max_height = 0.70F;
      } else if (ix <= 10) {
        c.valid = false;   // 1.0 m LiDAR shadow gap right off the cliff
      } else {
        c.height = 0.0F;   // Warehouse floor below
        c.max_height = 0.0F;
      }
    }
  }

  std::vector<TraversabilityCell> out;
  TraversabilityAnalyzer analyzer;
  analyzer.analyze(grid, kNx, kNy, out);

  // Platform rim cell (ix = 5) facing the shadow drop-off must be blocked
  EXPECT_EQ(out[5 * kNx + 5].classification, CellClass::kUntraversable);
  EXPECT_EQ(out[5 * kNx + 5].cost, 100);
  // Interior platform cell (ix = 3) must remain safe
  EXPECT_EQ(out[5 * kNx + 3].classification, CellClass::kSafe);
}

TEST(TraversabilityTest, AllowsGentleRampAcrossShadowGap) {
  constexpr std::size_t kNx = 16;
  constexpr std::size_t kNy = 10;
  constexpr double kRes = 0.20;
  const double ramp_slope = std::atan2(0.70, 4.0);
  auto grid = make_grid(kNx, kNy, kRes);
  for (std::size_t iy = 0; iy < kNy; ++iy) {
    for (std::size_t ix = 0; ix < kNx; ++ix) {
      auto& c = grid[iy * kNx + ix];
      const float h = static_cast<float>((static_cast<double>(kNx - 1 - ix) * kRes) *
                                         std::tan(ramp_slope));
      c.height = h;
      c.max_height = h;
      if (ix >= 6 && ix <= 9) {
        c.valid = false;  // 0.8 m unobserved gap inside gentle 9.9 deg ramp
      }
    }
  }

  std::vector<TraversabilityCell> out;
  TraversabilityAnalyzer analyzer;
  analyzer.analyze(grid, kNx, kNy, out);

  EXPECT_NE(out[5 * kNx + 5].classification, CellClass::kUntraversable);
}

TEST(TraversabilityTest, AllowsFlatFloorNextToShadow) {
  constexpr std::size_t kNx = 14;
  constexpr std::size_t kNy = 10;
  auto grid = make_grid(kNx, kNy, 0.20);
  for (std::size_t iy = 0; iy < kNy; ++iy) {
    for (std::size_t ix = 5; ix <= 8; ++ix) {
      grid[iy * kNx + ix].valid = false;  // Shadow gap on flat floor
    }
  }

  std::vector<TraversabilityCell> out;
  TraversabilityAnalyzer analyzer;
  analyzer.analyze(grid, kNx, kNy, out);

  EXPECT_EQ(out[5 * kNx + 4].classification, CellClass::kSafe);
  EXPECT_EQ(out[5 * kNx + 4].cost, 0);
}
