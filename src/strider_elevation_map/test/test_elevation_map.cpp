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

#include "strider_elevation_map/elevation_map.hpp"

#include <gtest/gtest.h>

using strider::elevation_map::ElevationMap;
using strider::elevation_map::ElevationMapConfig;

TEST(ElevationMapTest, RecursiveKalmanFusionReducesVariance) {
  ElevationMapConfig cfg;
  cfg.size_x_m = 4.0;
  cfg.size_y_m = 4.0;
  cfg.resolution_m = 0.2;
  ElevationMap map(cfg);
  map.reset(0.0, 0.0);

  ASSERT_TRUE(map.integrate_point(0.1, 0.1, 0.20, 0.0));
  const auto* c1 = map.at_world(0.1, 0.1);
  ASSERT_NE(c1, nullptr);
  const float initial_var = c1->variance;

  for (int i = 0; i < 10; ++i) {
    ASSERT_TRUE(map.integrate_point(0.1, 0.1, 0.22, 0.0));
  }

  const auto* c2 = map.at_world(0.1, 0.1);
  ASSERT_NE(c2, nullptr);
  EXPECT_TRUE(c2->valid);
  EXPECT_NEAR(c2->mean, 0.218F, 0.01F);
  EXPECT_LT(c2->variance, initial_var);
}

TEST(ElevationMapTest, RingBufferScrollPreservesOverlapAndClearsNewEdge) {
  ElevationMapConfig cfg;
  cfg.size_x_m = 4.0;
  cfg.size_y_m = 4.0;
  cfg.resolution_m = 0.2;
  ElevationMap map(cfg);
  map.reset(0.0, 0.0);

  ASSERT_TRUE(map.integrate_point(0.5, 0.1, 0.35, 0.0));
  map.move_center(1.0, 0.0);

  const auto* kept = map.at_world(0.5, 0.1);
  ASSERT_NE(kept, nullptr);
  EXPECT_TRUE(kept->valid);
  EXPECT_NEAR(kept->mean, 0.35F, 1e-4F);

  // Newly exposed leading edge cell must start empty/invalid
  const auto* fresh = map.at_world(2.8, 0.1);
  ASSERT_NE(fresh, nullptr);
  EXPECT_FALSE(fresh->valid);
}

TEST(ElevationMapTest, TallObstaclePreservesGroundMeanAndRecordsMaxHeight) {
  ElevationMapConfig cfg;
  cfg.obstacle_height_margin_m = 0.35;
  ElevationMap map(cfg);
  map.reset(0.0, 0.0);

  ASSERT_TRUE(map.integrate_point(0.1, 0.1, 0.0, 0.0));
  ASSERT_TRUE(map.integrate_point(0.1, 0.1, 1.1, 0.0));

  const auto* c = map.at_world(0.1, 0.1);
  ASSERT_NE(c, nullptr);
  EXPECT_NEAR(c->mean, 0.0F, 1e-4F);
  EXPECT_NEAR(c->max_height, 1.1F, 1e-4F);
}

TEST(ElevationMapTest, AgingIncreasesVariance) {
  ElevationMapConfig cfg;
  cfg.process_noise_var_per_sec = 0.01;
  cfg.obstacle_decay_mps = 0.5;
  ElevationMap map(cfg);
  map.reset(0.0, 0.0);

  ASSERT_TRUE(map.integrate_point(0.0, 0.0, 0.1, 0.0));
  ASSERT_TRUE(map.integrate_point(0.0, 0.0, 1.1, 0.0));
  const float before = map.at_world(0.0, 0.0)->variance;
  const float max_before = map.at_world(0.0, 0.0)->max_height;
  map.age(2.0);
  const float after = map.at_world(0.0, 0.0)->variance;
  const float max_after = map.at_world(0.0, 0.0)->max_height;
  EXPECT_GT(after, before);
  EXPECT_LT(max_after, max_before);
  EXPECT_NEAR(max_after, 0.1F, 1e-4F);
}

TEST(ElevationMapTest, OutOfBoundsAndHeightFilteredPointsIgnored) {
  ElevationMapConfig cfg;
  cfg.size_x_m = 2.0;
  cfg.size_y_m = 2.0;
  ElevationMap map(cfg);
  map.reset(0.0, 0.0);

  EXPECT_FALSE(map.integrate_point(5.0, 0.0, 0.0, 0.0));
  EXPECT_FALSE(map.integrate_point(0.0, 0.0, 2.5, 0.0));
  EXPECT_FALSE(map.integrate_point(0.0, 0.0, -1.5, 0.0));
}

TEST(ElevationMapTest, HighVarianceDipDoesNotCarvePhantomCliff) {
  ElevationMapConfig cfg;
  cfg.size_x_m = 4.0;
  cfg.size_y_m = 4.0;
  cfg.resolution_m = 0.2;
  ElevationMap map(cfg);
  map.reset(0.0, 0.0);

  // Establish solid flat floor with several low-variance observations
  for (int i = 0; i < 8; ++i) {
    ASSERT_TRUE(map.integrate_point(0.1, 0.1, 0.0, 0.0, 0.001));
  }
  // A single high-variance far-range tilt-bounce dip (-0.50 m) must barely move the floor
  ASSERT_TRUE(map.integrate_point(0.1, 0.1, -0.50, 0.0, 0.04));
  const auto* c = map.at_world(0.1, 0.1);
  ASSERT_NE(c, nullptr);
  EXPECT_NEAR(c->mean, 0.0F, 0.03F);
}
