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

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>

namespace strider::state_estimator {

Eskf::Eskf(const EskfConfig& config) : config_(config), gravity_(0.0, 0.0, -config.gravity_mps2) {
  reset();
}

void Eskf::reset(const Eigen::Vector3d& position, const Eigen::Quaterniond& orientation) {
  p_ = position;
  v_.setZero();
  q_ = orientation.normalized();
  b_a_.setZero();
  b_g_.setZero();

  P_.setZero();
  P_.block<3, 3>(0, 0).diagonal().setConstant(0.01);     // position (m^2)
  P_.block<3, 3>(3, 3).diagonal().setConstant(0.04);     // velocity (m^2/s^2)
  P_.block<3, 3>(6, 6).diagonal().setConstant(0.005);    // orientation (rad^2)
  P_.block<3, 3>(9, 9).diagonal().setConstant(0.002);    // accel bias
  P_.block<3, 3>(12, 12).diagonal().setConstant(0.001);  // gyro bias

  slip_detected_ = false;
  last_mahalanobis_dist_ = 0.0;
  consecutive_rejections_ = 0;
  total_updates_ = 0;
  total_rejections_ = 0;
}

Eigen::Matrix3d Eskf::skew(const Eigen::Vector3d& w) {
  Eigen::Matrix3d m;
  m << 0.0, -w.z(), w.y(),  //
      w.z(), 0.0, -w.x(),   //
      -w.y(), w.x(), 0.0;
  return m;
}

Eigen::Quaterniond Eskf::exp_quat(const Eigen::Vector3d& theta) {
  const double angle = theta.norm();
  if (angle < 1e-8) {
    return Eigen::Quaterniond(1.0, 0.5 * theta.x(), 0.5 * theta.y(), 0.5 * theta.z()).normalized();
  }
  const Eigen::Vector3d axis = theta / angle;
  return Eigen::Quaterniond(Eigen::AngleAxisd(angle, axis));
}

double Eskf::wrap_angle(double angle_rad) {
  return std::atan2(std::sin(angle_rad), std::cos(angle_rad));
}

void Eskf::symmetrize_covariance() {
  P_ = 0.5 * (P_ + P_.transpose());
}

void Eskf::inject_error(const ErrorVec& dx) {
  p_ += dx.segment<3>(0);
  v_ += dx.segment<3>(3);
  const Eigen::Vector3d dtheta = dx.segment<3>(6);
  q_ = (q_ * exp_quat(dtheta)).normalized();
  b_a_ += dx.segment<3>(9);
  b_g_ += dx.segment<3>(12);

  // Attitude reset Jacobian G = I - [0.5 * dtheta]_x on the orientation error block
  if (dtheta.squaredNorm() > 1e-12) {
    StateCov G = StateCov::Identity();
    G.block<3, 3>(6, 6) -= 0.5 * skew(dtheta);
    P_ = G * P_ * G.transpose();
  }
  symmetrize_covariance();
}

void Eskf::predict_imu(const Eigen::Vector3d& accel_body, const Eigen::Vector3d& gyro_body,
                       double dt_sec) {
  if (dt_sec <= 0.0) {
    return;
  }

  const Eigen::Vector3d a_corr = accel_body - b_a_;
  const Eigen::Vector3d w_corr = gyro_body - b_g_;
  const Eigen::Matrix3d R = q_.toRotationMatrix();
  const Eigen::Vector3d a_world = R * a_corr + gravity_;

  // Nominal state propagation
  p_ += v_ * dt_sec + 0.5 * a_world * dt_sec * dt_sec;
  v_ += a_world * dt_sec;
  q_ = (q_ * exp_quat(w_corr * dt_sec)).normalized();

  // Error-state transition Jacobian F_x (15x15)
  StateCov Fx = StateCov::Identity();
  Fx.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity() * dt_sec;
  Fx.block<3, 3>(3, 6) = -R * skew(a_corr) * dt_sec;
  Fx.block<3, 3>(3, 9) = -R * dt_sec;
  Fx.block<3, 3>(6, 6) = exp_quat(-w_corr * dt_sec).toRotationMatrix();
  Fx.block<3, 3>(6, 12) = -Eigen::Matrix3d::Identity() * dt_sec;

  // Discrete process noise covariance Q
  StateCov Q = StateCov::Zero();
  const double dt = dt_sec;
  const double pos_var = config_.pos_process_noise * config_.pos_process_noise * dt;
  // Continuous-time IMU white noise integrates as sigma^2 * dt (not dt^2), keeping both
  // velocity and attitude covariance responsive to real terrain transitions on ramps.
  const double vel_var = config_.accel_noise_stddev * config_.accel_noise_stddev * dt;
  const double ang_var = config_.gyro_noise_stddev * config_.gyro_noise_stddev * dt;
  const double ba_var = config_.accel_bias_rw_stddev * config_.accel_bias_rw_stddev * dt;
  const double bg_var = config_.gyro_bias_rw_stddev * config_.gyro_bias_rw_stddev * dt;

  Q.block<3, 3>(0, 0).diagonal().setConstant(pos_var);
  Q.block<3, 3>(3, 3).diagonal().setConstant(vel_var);
  Q.block<3, 3>(6, 6).diagonal().setConstant(ang_var);
  Q.block<3, 3>(9, 9).diagonal().setConstant(ba_var);
  Q.block<3, 3>(12, 12).diagonal().setConstant(bg_var);

  P_ = Fx * P_ * Fx.transpose() + Q;
  symmetrize_covariance();
}

UpdateResult Eskf::update_body_velocity(const Eigen::Vector3d& vel_body_meas) {
  ++total_updates_;

  const Eigen::Matrix3d R = q_.toRotationMatrix();
  const Eigen::Vector3d v_body_hat = R.transpose() * v_;
  const Eigen::Vector3d r = vel_body_meas - v_body_hat;

  // H = d(R^T v) / dx -> [dv block: R^T, dtheta block: [v_body_hat]_x]
  Eigen::Matrix<double, 3, 15> H = Eigen::Matrix<double, 3, 15>::Zero();
  H.block<3, 3>(0, 3) = R.transpose();
  H.block<3, 3>(0, 6) = skew(v_body_hat);

  const double var = config_.leg_vel_stddev_mps * config_.leg_vel_stddev_mps;
  const Eigen::Matrix3d R_meas = Eigen::Matrix3d::Identity() * var;
  const Eigen::Matrix3d S = H * P_ * H.transpose() + R_meas;

  const Eigen::LLT<Eigen::Matrix3d> llt(S);
  const Eigen::Vector3d S_inv_r = llt.solve(r);
  const double d2 = std::max(0.0, r.dot(S_inv_r));
  const double d = std::sqrt(d2);

  last_mahalanobis_dist_ = d;
  const double threshold = config_.vel_mahalanobis_threshold;

  if (d > threshold) {
    // Foot slip detected: reject outlier measurement so state does not jump.
    slip_detected_ = true;
    ++consecutive_rejections_;
    ++total_rejections_;
    return {false, d, threshold};
  }

  // Accepted update (Joseph-form covariance update preserves PSD symmetry)
  const Eigen::Matrix<double, 15, 3> PHt = P_ * H.transpose();
  const Eigen::Matrix<double, 15, 3> K = llt.solve(PHt.transpose()).transpose();
  const ErrorVec dx = K * r;
  const StateCov I_KH = StateCov::Identity() - K * H;
  P_ = I_KH * P_ * I_KH.transpose() + K * R_meas * K.transpose();
  inject_error(dx);

  slip_detected_ = false;
  consecutive_rejections_ = 0;
  return {true, d, threshold};
}

UpdateResult Eskf::update_position(const Eigen::Vector3d& pos_world_meas) {
  ++total_updates_;

  const Eigen::Vector3d r = pos_world_meas - p_;
  Eigen::Matrix<double, 3, 15> H = Eigen::Matrix<double, 3, 15>::Zero();
  H.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity();

  const double var = config_.position_meas_stddev_m * config_.position_meas_stddev_m;
  const Eigen::Matrix3d R_meas = Eigen::Matrix3d::Identity() * var;
  const Eigen::Matrix3d S = H * P_ * H.transpose() + R_meas;

  const Eigen::LLT<Eigen::Matrix3d> llt(S);
  const double d2 = std::max(0.0, r.dot(llt.solve(r)));
  const double d = std::sqrt(d2);

  last_mahalanobis_dist_ = d;
  const double threshold = config_.pos_mahalanobis_threshold;

  if (d > threshold) {
    ++consecutive_rejections_;
    ++total_rejections_;
    return {false, d, threshold};
  }

  const Eigen::Matrix<double, 15, 3> PHt = P_ * H.transpose();
  const Eigen::Matrix<double, 15, 3> K = llt.solve(PHt.transpose()).transpose();
  const ErrorVec dx = K * r;
  const StateCov I_KH = StateCov::Identity() - K * H;
  P_ = I_KH * P_ * I_KH.transpose() + K * R_meas * K.transpose();
  inject_error(dx);

  consecutive_rejections_ = 0;
  return {true, d, threshold};
}

UpdateResult Eskf::update_yaw(double yaw_rad) {
  ++total_updates_;

  const double r = wrap_angle(yaw_rad - yaw());
  Eigen::Matrix<double, 1, 15> H = Eigen::Matrix<double, 1, 15>::Zero();
  H(0, 8) = 1.0;

  const double R_meas = config_.yaw_meas_stddev_rad * config_.yaw_meas_stddev_rad;
  const double S = (H * P_ * H.transpose())(0, 0) + R_meas;
  const double d = std::abs(r) / std::sqrt(std::max(S, 1e-12));

  last_mahalanobis_dist_ = d;
  const double threshold = config_.yaw_mahalanobis_threshold;

  if (d > threshold) {
    ++consecutive_rejections_;
    ++total_rejections_;
    return {false, d, threshold};
  }

  const ErrorVec K = (P_ * H.transpose()) / S;
  const ErrorVec dx = K * r;
  const StateCov I_KH = StateCov::Identity() - K * H;
  P_ = I_KH * P_ * I_KH.transpose() + K * R_meas * K.transpose();
  inject_error(dx);

  return {true, d, threshold};
}

void Eskf::update_orientation(const Eigen::Quaterniond& q_meas, double stddev_rad) {
  Eigen::Quaterniond q_target = q_meas.normalized();
  if (q_.dot(q_target) < 0.0) {
    q_target.coeffs() = -q_target.coeffs();
  }
  const Eigen::AngleAxisd aa(q_.conjugate() * q_target);
  const Eigen::Vector3d r = aa.axis() * wrap_angle(aa.angle());

  Eigen::Matrix<double, 3, 15> H = Eigen::Matrix<double, 3, 15>::Zero();
  H.block<3, 3>(0, 6) = Eigen::Matrix3d::Identity();

  const double var = stddev_rad * stddev_rad;
  const Eigen::Matrix3d R_meas = Eigen::Matrix3d::Identity() * var;
  const Eigen::Matrix3d S = H * P_ * H.transpose() + R_meas;
  const Eigen::LLT<Eigen::Matrix3d> llt(S);
  const Eigen::Matrix<double, 15, 3> PHt = P_ * H.transpose();
  const Eigen::Matrix<double, 15, 3> K = llt.solve(PHt.transpose()).transpose();
  const ErrorVec dx = K * r;
  const StateCov I_KH = StateCov::Identity() - K * H;
  P_ = I_KH * P_ * I_KH.transpose() + K * R_meas * K.transpose();
  inject_error(dx);
}

void Eskf::apply_zupt() {
  // Zero-velocity pseudo-measurement (bypasses slip gate since robot is commanded halted)
  Eigen::Matrix<double, 3, 15> H = Eigen::Matrix<double, 3, 15>::Zero();
  H.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d r = -v_;
  constexpr double kZuptVar = 0.0025;  // (0.05 m/s)^2
  const Eigen::Matrix3d R_meas = Eigen::Matrix3d::Identity() * kZuptVar;
  const Eigen::Matrix3d S = H * P_ * H.transpose() + R_meas;
  const Eigen::LLT<Eigen::Matrix3d> llt(S);
  const Eigen::Matrix<double, 15, 3> PHt = P_ * H.transpose();
  const Eigen::Matrix<double, 15, 3> K = llt.solve(PHt.transpose()).transpose();
  const ErrorVec dx = K * r;
  const StateCov I_KH = StateCov::Identity() - K * H;
  P_ = I_KH * P_ * I_KH.transpose() + K * R_meas * K.transpose();
  inject_error(dx);
}

void Eskf::update_height(double z_world_m, double stddev_m) {
  Eigen::Matrix<double, 1, 15> H = Eigen::Matrix<double, 1, 15>::Zero();
  H(0, 2) = 1.0;
  const double r = z_world_m - p_.z();
  const double R_meas = stddev_m * stddev_m;
  const double S = (H * P_ * H.transpose())(0, 0) + R_meas;
  const ErrorVec K = (P_ * H.transpose()) / S;
  const ErrorVec dx = K * r;
  const StateCov I_KH = StateCov::Identity() - K * H;
  P_ = I_KH * P_ * I_KH.transpose() + K * R_meas * K.transpose();
  inject_error(dx);
}

double Eskf::yaw() const {
  const double siny_cosp = 2.0 * (q_.w() * q_.z() + q_.x() * q_.y());
  const double cosy_cosp = 1.0 - 2.0 * (q_.y() * q_.y() + q_.z() * q_.z());
  return std::atan2(siny_cosp, cosy_cosp);
}

EstimatorHealthSnapshot Eskf::health() const {
  EstimatorHealthSnapshot h;
  h.position_cov_trace = P_.block<3, 3>(0, 0).trace();
  const double max_pos_var = P_.block<3, 3>(0, 0).diagonal().maxCoeff();
  const double max_ang_var = P_.block<3, 3>(6, 6).diagonal().maxCoeff();
  h.max_position_std_m = std::sqrt(std::max(0.0, max_pos_var));
  h.max_orientation_std_rad = std::sqrt(std::max(0.0, max_ang_var));
  h.slip_detected = slip_detected_;
  h.last_mahalanobis_dist = last_mahalanobis_dist_;
  h.gating_threshold = config_.vel_mahalanobis_threshold;
  h.consecutive_rejections = consecutive_rejections_;
  h.total_updates = total_updates_;
  h.total_rejections = total_rejections_;
  h.degraded = (consecutive_rejections_ >= config_.max_consecutive_rejections) ||
               (h.max_position_std_m > config_.max_position_std_m) ||
               (h.max_orientation_std_rad > config_.max_orientation_std_rad);
  return h;
}

}  // namespace strider::state_estimator
