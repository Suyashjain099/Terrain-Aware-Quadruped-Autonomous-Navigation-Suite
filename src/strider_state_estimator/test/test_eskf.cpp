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

#include "strider_state_estimator/eskf.hpp"

#include <cmath>
#include <gtest/gtest.h>

using strider::state_estimator::Eskf;
using strider::state_estimator::EskfConfig;

TEST(EskfTest, StationaryRobotStaysAtOrigin) {
  EskfConfig cfg;
  Eskf eskf(cfg);
  const Eigen::Vector3d accel_static(0.0, 0.0, cfg.gravity_mps2);
  const Eigen::Vector3d gyro_zero = Eigen::Vector3d::Zero();

  for (int i = 0; i < 500; ++i) {
    eskf.predict_imu(accel_static, gyro_zero, 0.01);
    if (i % 5 == 0) {
      const auto res = eskf.update_body_velocity(Eigen::Vector3d::Zero());
      EXPECT_TRUE(res.accepted);
    }
  }

  EXPECT_LT(eskf.position().norm(), 1e-4);
  EXPECT_LT(eskf.velocity().norm(), 1e-4);
  EXPECT_NEAR(eskf.orientation().angularDistance(Eigen::Quaterniond::Identity()), 0.0, 1e-5);
}

TEST(EskfTest, ConstantVelocityTracksAccurately) {
  EskfConfig cfg;
  Eskf eskf(cfg);
  const Eigen::Vector3d accel_static(0.0, 0.0, cfg.gravity_mps2);
  const Eigen::Vector3d gyro_zero = Eigen::Vector3d::Zero();
  const Eigen::Vector3d true_vel(0.6, 0.0, 0.0);

  // Brief 1 s acceleration from 0 -> 0.6 m/s
  for (int i = 0; i < 100; ++i) {
    eskf.predict_imu(Eigen::Vector3d(0.6, 0.0, cfg.gravity_mps2), gyro_zero, 0.01);
  }
  // Cruise for 4 s with leg odometry updates
  for (int i = 0; i < 400; ++i) {
    eskf.predict_imu(accel_static, gyro_zero, 0.01);
    if (i % 2 == 0) {
      const auto res = eskf.update_body_velocity(true_vel);
      EXPECT_TRUE(res.accepted);
    }
  }

  // True distance = 0.5 * 0.6 * 1^2 + 0.6 * 4 = 2.7 m
  EXPECT_NEAR(eskf.position().x(), 2.7, 0.05);
  EXPECT_NEAR(eskf.position().y(), 0.0, 0.02);
  EXPECT_NEAR(eskf.velocity().x(), 0.6, 0.02);
}

TEST(EskfTest, EstimatesGyroBiasWithYawUpdates) {
  EskfConfig cfg;
  cfg.gyro_bias_rw_stddev = 0.005;
  Eskf eskf(cfg);

  const double true_bias_z = 0.08;
  const Eigen::Vector3d accel_static(0.0, 0.0, cfg.gravity_mps2);
  const Eigen::Vector3d biased_gyro(0.0, 0.0, true_bias_z);

  for (int i = 0; i < 600; ++i) {
    eskf.predict_imu(accel_static, biased_gyro, 0.01);
    if (i % 5 == 0) {
      eskf.update_yaw(0.0);
    }
  }

  EXPECT_NEAR(eskf.gyro_bias().z(), true_bias_z, 0.015);
  EXPECT_NEAR(eskf.yaw(), 0.0, 0.02);
}

TEST(EskfTest, RejectsFootSlipOutliersViaMahalanobisGate) {
  EskfConfig cfg;
  cfg.vel_mahalanobis_threshold = 3.5;
  cfg.max_consecutive_rejections = 3;
  Eskf eskf(cfg);

  const Eigen::Vector3d accel_static(0.0, 0.0, cfg.gravity_mps2);
  const Eigen::Vector3d gyro_zero = Eigen::Vector3d::Zero();

  // Warm up with clean stationary measurements so covariance tightens
  for (int i = 0; i < 50; ++i) {
    eskf.predict_imu(accel_static, gyro_zero, 0.01);
    eskf.update_body_velocity(Eigen::Vector3d::Zero());
  }

  // Inject 10 severe foot-slip velocity spikes (+2.5 m/s)
  for (int i = 0; i < 10; ++i) {
    eskf.predict_imu(accel_static, gyro_zero, 0.01);
    const auto res = eskf.update_body_velocity(Eigen::Vector3d(2.5, 0.0, 0.0));
    EXPECT_FALSE(res.accepted);
    EXPECT_GT(res.mahalanobis_dist, cfg.vel_mahalanobis_threshold);
  }

  const auto health = eskf.health();
  EXPECT_TRUE(health.slip_detected);
  EXPECT_TRUE(health.degraded);
  EXPECT_EQ(health.total_rejections, 10U);
  // Position stays near zero despite repeated slip outliers
  EXPECT_LT(eskf.position().norm(), 0.05);
  EXPECT_LT(eskf.velocity().norm(), 0.05);
}

TEST(EskfTest, YawUpdateHandlesPiWraparound) {
  Eskf eskf;
  const double almost_pi = M_PI - 0.02;
  eskf.reset(Eigen::Vector3d::Zero(),
             Eigen::Quaterniond(Eigen::AngleAxisd(almost_pi, Eigen::Vector3d::UnitZ())));

  const auto res = eskf.update_yaw(-M_PI + 0.02);
  EXPECT_TRUE(res.accepted);
  EXPECT_LT(res.mahalanobis_dist, 1.0);
}

TEST(EskfTest, CovarianceRemainsSymmetricAndPositive) {
  EskfConfig cfg;
  Eskf eskf(cfg);
  const Eigen::Vector3d accel_static(0.0, 0.0, cfg.gravity_mps2);

  for (int i = 0; i < 100; ++i) {
    eskf.predict_imu(accel_static, Eigen::Vector3d(0.01, -0.02, 0.05), 0.01);
    if (i % 4 == 0) {
      eskf.update_body_velocity(Eigen::Vector3d(0.0, 0.0, 0.0));
      eskf.update_position(Eigen::Vector3d::Zero());
    }
  }

  const auto& P = eskf.covariance();
  EXPECT_NEAR((P - P.transpose()).norm(), 0.0, 1e-10);
  for (int d = 0; d < 15; ++d) {
    EXPECT_GT(P(d, d), 0.0);
  }
}
