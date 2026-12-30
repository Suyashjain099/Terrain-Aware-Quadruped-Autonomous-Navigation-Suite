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

#include "strider_fault_injector/fault_engine.hpp"

#include <gtest/gtest.h>

using strider::fault_injector::BaselineNoiseConfig;
using strider::fault_injector::FaultEngine;
using strider::fault_injector::FaultSpec;
using strider::fault_injector::FaultType;
using strider::fault_injector::ImuSample;
using strider::fault_injector::OdomSample;

TEST(FaultEngineTest, RejectsInvalidFaultType) {
  FaultEngine engine;
  FaultSpec bad{FaultType::kNone, true, 1.0, 0.0, 1};
  EXPECT_FALSE(engine.apply_command(bad, 0.0));
  EXPECT_FALSE(FaultEngine::is_valid_type(0));
  EXPECT_FALSE(FaultEngine::is_valid_type(99));
  EXPECT_TRUE(FaultEngine::is_valid_type(static_cast<uint8_t>(FaultType::kFootSlip)));
  EXPECT_TRUE(FaultEngine::is_valid_type(static_cast<uint8_t>(FaultType::kDynamicObstacle)));
}

TEST(FaultEngineTest, FootSlipIsDeterministicForSameSeed) {
  BaselineNoiseConfig cfg;
  cfg.linear_vel_stddev_mps = 0.0;
  cfg.yaw_rate_stddev_rps = 0.0;
  cfg.seed = 7;

  FaultEngine a(cfg);
  FaultEngine b(cfg);

  const FaultSpec spec{FaultType::kFootSlip, true, 0.8, 0.0, 12345};
  ASSERT_TRUE(a.apply_command(spec, 0.0));
  ASSERT_TRUE(b.apply_command(spec, 0.0));

  const OdomSample truth{{1.0, 2.0, 0.0}, {0.5, 0.0, 0.0}, 0.25, 0.0};
  for (int i = 0; i < 20; ++i) {
    const auto out_a = a.process_leg_odom(truth, 0.02);
    const auto out_b = b.process_leg_odom(truth, 0.02);
    EXPECT_DOUBLE_EQ(out_a.linear_vel.x, out_b.linear_vel.x);
    EXPECT_DOUBLE_EQ(out_a.linear_vel.y, out_b.linear_vel.y);
    EXPECT_DOUBLE_EQ(out_a.position.x, out_b.position.x);
    EXPECT_DOUBLE_EQ(out_a.position.y, out_b.position.y);
  }
  EXPECT_GT(std::hypot(a.slip_offset().x, a.slip_offset().y), 0.1);
}

TEST(FaultEngineTest, ImuGyroDriftAccumulatesClampsAndResets) {
  BaselineNoiseConfig cfg;
  cfg.max_gyro_bias_radps = 0.3;
  FaultEngine engine(cfg);

  ASSERT_TRUE(engine.apply_command({FaultType::kImuGyroDrift, true, 0.2, 0.0, 1}, 0.0));

  const ImuSample raw{{0.0, 0.0, 0.0}, {0.0, 0.0, 9.81}};
  const auto s1 = engine.process_imu(raw, 0.5);
  EXPECT_NEAR(s1.gyro.z, 0.1, 1e-9);

  // Exceed clamp
  const auto s2 = engine.process_imu(raw, 5.0);
  EXPECT_NEAR(s2.gyro.z, 0.3, 1e-9);

  engine.clear_all();
  EXPECT_FALSE(engine.is_active(FaultType::kImuGyroDrift));
  const auto s3 = engine.process_imu(raw, 0.5);
  EXPECT_DOUBLE_EQ(s3.gyro.z, 0.0);
}

TEST(FaultEngineTest, DropoutModesBlackoutAndProbabilistic) {
  FaultEngine engine;
  ASSERT_TRUE(engine.apply_command({FaultType::kLidarDropout, true, 1.0, 0.0, 99}, 0.0));
  for (int i = 0; i < 50; ++i) {
    EXPECT_TRUE(engine.should_drop_lidar());
  }

  ASSERT_TRUE(engine.apply_command({FaultType::kDepthDropout, true, 0.5, 0.0, 99}, 0.0));
  int dropped = 0;
  constexpr int kTrials = 1000;
  for (int i = 0; i < kTrials; ++i) {
    if (engine.should_drop_depth()) {
      ++dropped;
    }
  }
  EXPECT_GT(dropped, 400);
  EXPECT_LT(dropped, 600);

  engine.clear_all();
  EXPECT_FALSE(engine.should_drop_lidar());
  EXPECT_FALSE(engine.should_drop_depth());
}

TEST(FaultEngineTest, TimedFaultsExpireAutomatically) {
  FaultEngine engine;
  ASSERT_TRUE(engine.apply_command({FaultType::kFootSlip, true, 1.0, 2.0, 11}, 10.0));
  EXPECT_TRUE(engine.is_active(FaultType::kFootSlip));

  auto expired_early = engine.expire_faults(11.9);
  EXPECT_FALSE(expired_early[static_cast<std::size_t>(FaultType::kFootSlip)]);
  EXPECT_TRUE(engine.is_active(FaultType::kFootSlip));

  auto expired_now = engine.expire_faults(12.0);
  EXPECT_TRUE(expired_now[static_cast<std::size_t>(FaultType::kFootSlip)]);
  EXPECT_FALSE(engine.is_active(FaultType::kFootSlip));
}
