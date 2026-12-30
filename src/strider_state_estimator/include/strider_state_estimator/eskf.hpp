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

#ifndef STRIDER_STATE_ESTIMATOR__ESKF_HPP_
#define STRIDER_STATE_ESTIMATOR__ESKF_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>

namespace strider::state_estimator {

/// 15-DOF error-state layout: [dp(0..2), dv(3..5), dtheta(6..8), dba(9..11), dbg(12..14)].
using StateCov = Eigen::Matrix<double, 15, 15>;
using ErrorVec = Eigen::Matrix<double, 15, 1>;

/// Configuration parameters for the ESKF and Mahalanobis slip gating.
struct EskfConfig {
  // Continuous-time IMU noise densities
  double accel_noise_stddev{0.08};     ///< m/s^2 / sqrt(Hz)
  double gyro_noise_stddev{0.008};     ///< rad/s / sqrt(Hz)
  double accel_bias_rw_stddev{0.002};  ///< m/s^3 / sqrt(Hz)
  double gyro_bias_rw_stddev{0.0005};  ///< rad/s^2 / sqrt(Hz)
  double pos_process_noise{0.002};     ///< Small floor for numerical stability (m)

  // Measurement noise standard deviations
  double leg_vel_stddev_mps{0.05};
  double position_meas_stddev_m{0.05};
  double yaw_meas_stddev_rad{0.02};

  // Mahalanobis outlier / foot-slip gating
  double vel_mahalanobis_threshold{3.5};  ///< ~99% chi-square gate (3 DOF)
  double pos_mahalanobis_threshold{4.5};
  double yaw_mahalanobis_threshold{3.5};

  // Estimator health thresholds consumed by strider_mission
  double max_position_std_m{0.5};
  double max_orientation_std_rad{0.25};
  uint32_t max_consecutive_rejections{5};

  double gravity_mps2{9.80665};
};

/// Result returned by a gated measurement update.
struct UpdateResult {
  bool accepted{false};
  double mahalanobis_dist{0.0};
  double threshold{0.0};
};

/// Diagnostic snapshot for monitoring and publishing EstimatorHealth.
struct EstimatorHealthSnapshot {
  double position_cov_trace{0.0};
  double max_position_std_m{0.0};
  double max_orientation_std_rad{0.0};
  bool slip_detected{false};
  double last_mahalanobis_dist{0.0};
  double gating_threshold{0.0};
  uint32_t consecutive_rejections{0};
  uint32_t total_updates{0};
  uint32_t total_rejections{0};
  bool degraded{false};
};

/**
 * @brief Pure C++20 15-DOF Error-State Kalman Filter (ESKF).
 *
 * Nominal state: position p (odom), velocity v (odom), quaternion q (body->odom),
 * accelerometer bias b_a (body), gyroscope bias b_g (body).
 *
 * Fuses high-rate IMU propagation with body-frame leg-odometry velocity updates,
 * using Mahalanobis distance gating to reject foot-slip outliers. Zero ROS
 * dependencies and zero dynamic heap allocation inside predict/update paths.
 */
class Eskf {
 public:
  explicit Eskf(const EskfConfig& config = {});

  /// Reset state, covariance, and health counters.
  void reset(const Eigen::Vector3d& position = Eigen::Vector3d::Zero(),
             const Eigen::Quaterniond& orientation = Eigen::Quaterniond::Identity());

  /// Propagate nominal state and error covariance with one IMU sample.
  void predict_imu(const Eigen::Vector3d& accel_body, const Eigen::Vector3d& gyro_body,
                   double dt_sec);

  /// Fuse a body-frame velocity measurement (leg odometry) with Mahalanobis slip gating.
  UpdateResult update_body_velocity(const Eigen::Vector3d& vel_body_meas);

  /// Fuse a world-frame position measurement (optional VO/anchor) with gating.
  UpdateResult update_position(const Eigen::Vector3d& pos_world_meas);

  /// Fuse a world-frame yaw measurement (rad) with angle wraparound and gating.
  UpdateResult update_yaw(double yaw_rad);

  /// Fuse a full 3D attitude quaternion (body -> odom) with gentle measurement noise.
  void update_orientation(const Eigen::Quaterniond& q_meas, double stddev_rad = 0.04);

  /// Apply a gentle zero-velocity update (ZUPT) when the robot is commanded to hold still.
  void apply_zupt();

  /// Fuse a scalar world-frame height measurement (e.g. leg-kinematic / baro Z).
  void update_height(double z_world_m, double stddev_m = 0.08);

  // Accessors (const-correct, zero copies for matrix/vector reads)
  const Eigen::Vector3d& position() const {
    return p_;
  }
  const Eigen::Vector3d& velocity() const {
    return v_;
  }
  const Eigen::Quaterniond& orientation() const {
    return q_;
  }
  const Eigen::Vector3d& accel_bias() const {
    return b_a_;
  }
  const Eigen::Vector3d& gyro_bias() const {
    return b_g_;
  }
  const StateCov& covariance() const {
    return P_;
  }

  /// Current body-frame velocity implied by nominal state.
  Eigen::Vector3d body_velocity() const {
    return q_.conjugate() * v_;
  }

  /// Current yaw angle (rad, ZYX convention) of the nominal orientation.
  double yaw() const;

  /// Compute a health snapshot matching strider_msgs/msg/EstimatorHealth.
  EstimatorHealthSnapshot health() const;

 private:
  static Eigen::Matrix3d skew(const Eigen::Vector3d& w);
  static Eigen::Quaterniond exp_quat(const Eigen::Vector3d& theta);
  static double wrap_angle(double angle_rad);
  void inject_error(const ErrorVec& dx);
  void symmetrize_covariance();

  EskfConfig config_{};

  // Nominal state
  Eigen::Vector3d p_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d v_{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond q_{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d b_a_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d b_g_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d gravity_{0.0, 0.0, -9.80665};

  StateCov P_{StateCov::Identity()};

  // Health / slip diagnostics
  bool slip_detected_{false};
  double last_mahalanobis_dist_{0.0};
  uint32_t consecutive_rejections_{0};
  uint32_t total_updates_{0};
  uint32_t total_rejections_{0};
};

}  // namespace strider::state_estimator

#endif  // STRIDER_STATE_ESTIMATOR__ESKF_HPP_
