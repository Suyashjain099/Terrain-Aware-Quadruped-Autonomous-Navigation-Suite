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

#include "strider_msgs/msg/estimator_health.hpp"
#include "strider_state_estimator/eskf.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace strider::state_estimator {

class StateEstimatorNode final : public rclcpp::Node {
 public:
  StateEstimatorNode() : Node("strider_state_estimator") {
    EskfConfig cfg;
    cfg.accel_noise_stddev = declare_parameter<double>("accel_noise_stddev", 0.08);
    cfg.gyro_noise_stddev = declare_parameter<double>("gyro_noise_stddev", 0.008);
    cfg.accel_bias_rw_stddev = declare_parameter<double>("accel_bias_rw_stddev", 0.002);
    cfg.gyro_bias_rw_stddev = declare_parameter<double>("gyro_bias_rw_stddev", 0.0005);
    cfg.leg_vel_stddev_mps = declare_parameter<double>("leg_vel_stddev_mps", 0.05);
    cfg.vel_mahalanobis_threshold = declare_parameter<double>("vel_mahalanobis_threshold", 3.5);
    cfg.gravity_mps2 = declare_parameter<double>("gravity_mps2", 9.80665);
    cfg.max_position_std_m = declare_parameter<double>("max_position_std_m", 0.5);
    cfg.max_orientation_std_rad = declare_parameter<double>("max_orientation_std_rad", 0.25);
    cfg.max_consecutive_rejections =
        static_cast<uint32_t>(declare_parameter<int64_t>("max_consecutive_rejections", 5));

    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    fuse_leg_yaw_ = declare_parameter<bool>("fuse_leg_yaw", true);

    eskf_ = std::make_unique<Eskf>(cfg);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    const auto sensor_qos = rclcpp::SensorDataQoS();
    const auto reliable_qos = rclcpp::QoS(10).reliable();

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/state_estimator/odom", reliable_qos);
    health_pub_ =
        create_publisher<strider_msgs::msg::EstimatorHealth>("/estimator/health", reliable_qos);

    // Strictly consume faulted sensor streams (NEVER /ground_truth/odom!)
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "/imu/data", sensor_qos,
        [this](const sensor_msgs::msg::Imu::ConstSharedPtr& msg) { handle_imu(*msg); });

    leg_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/leg_odom", reliable_qos,
        [this](const nav_msgs::msg::Odometry::ConstSharedPtr& msg) { handle_leg_odom(*msg); });

    mission_enable_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/mission/enable", reliable_qos, [this](const std_msgs::msg::Bool::ConstSharedPtr& msg) {
          has_mission_enable_ = true;
          motion_enabled_ = msg->data;
        });

    RCLCPP_INFO(get_logger(), "strider_state_estimator ready (mahalanobis_gate=%.2f).",
                cfg.vel_mahalanobis_threshold);
  }

 private:
  void handle_imu(const sensor_msgs::msg::Imu& msg) {
    const Eigen::Vector3d accel(msg.linear_acceleration.x, msg.linear_acceleration.y,
                                msg.linear_acceleration.z);
    const Eigen::Vector3d gyro(msg.angular_velocity.x, msg.angular_velocity.y,
                               msg.angular_velocity.z);

    // Guard only against uninitialized zero-accel packets at startup.
    // Never drop valid legged-impact ticks: accel_clamped below bounds impulse spikes
    // while keeping gyro integration and position propagation (p += v*dt) alive on ramps!
    if (accel.norm() < 1.0) {
      return;
    }

    const double stamp_sec = rclcpp::Time(msg.header.stamp).seconds();
    if (!has_imu_stamp_) {
      last_imu_stamp_sec_ = stamp_sec;
      has_imu_stamp_ = true;
      return;
    }

    const double dt = stamp_sec - last_imu_stamp_sec_;
    if (dt <= 0.0 || dt > 0.1) {
      last_imu_stamp_sec_ = stamp_sec;
      return;
    }
    last_imu_stamp_sec_ = stamp_sec;

    // Keep IMU linear acceleration bounded against rigid-body contact/velocity impulse spikes
    const Eigen::Vector3d accel_clamped(std::clamp(accel.x(), -2.5, 2.5),
                                        std::clamp(accel.y(), -2.5, 2.5),
                                        std::clamp(accel.z(), 0.5 * 9.80665, 1.5 * 9.80665));
    eskf_->predict_imu(accel_clamped, gyro, dt);

    publish_state(msg.header.stamp);
  }

  void handle_leg_odom(const nav_msgs::msg::Odometry& msg) {
    const Eigen::Vector3d v_body(msg.twist.twist.linear.x, msg.twist.twist.linear.y,
                                 msg.twist.twist.linear.z);
    const UpdateResult res = eskf_->update_body_velocity(v_body);
    if (!res.accepted) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                           "Rejected leg_odom slip outlier (d=%.2f > %.2f)", res.mahalanobis_dist,
                           res.threshold);
    }

    // Fuse kinematic attitude to eliminate pitch/yaw lag on ramps and crests
    if (fuse_leg_yaw_) {
      const auto& q = msg.pose.pose.orientation;
      if (res.accepted) {
        eskf_->update_orientation(Eigen::Quaterniond(q.w, q.x, q.y, q.z), 0.02);
      } else {
        const double yaw_meas =
            std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        eskf_->update_yaw(yaw_meas);
      }
    }

    // Fuse smooth height when velocity update was accepted (keeps ramp crest aligned)
    if (res.accepted) {
      eskf_->update_height(msg.pose.pose.position.z, 0.02);
    }

    // ZUPT: when mission manager holds the robot halted (e.g. obstacle wait or slip pause),
    // prevent unanchored IMU acceleration bias from drifting velocity/height away.
    if (has_mission_enable_ && !motion_enabled_) {
      eskf_->apply_zupt();
      eskf_->update_height(msg.pose.pose.position.z, 0.08);
    }

    publish_state(msg.header.stamp);
    publish_health(msg.header.stamp);
  }

  void publish_state(const builtin_interfaces::msg::Time& stamp) {
    const auto& p = eskf_->position();
    const auto& q = eskf_->orientation();
    const Eigen::Vector3d v_body = eskf_->body_velocity();
    const auto& P = eskf_->covariance();

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = p.x();
    odom.pose.pose.position.y = p.y();
    odom.pose.pose.position.z = p.z();
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    odom.twist.twist.linear.x = v_body.x();
    odom.twist.twist.linear.y = v_body.y();
    odom.twist.twist.linear.z = v_body.z();

    // Populate diagonal pose/twist covariances for downstream consumers
    odom.pose.covariance[0] = P(0, 0);
    odom.pose.covariance[7] = P(1, 1);
    odom.pose.covariance[14] = P(2, 2);
    odom.pose.covariance[21] = P(6, 6);
    odom.pose.covariance[28] = P(7, 7);
    odom.pose.covariance[35] = P(8, 8);
    odom.twist.covariance[0] = P(3, 3);
    odom.twist.covariance[7] = P(4, 4);
    odom.twist.covariance[14] = P(5, 5);
    odom_pub_->publish(odom);

    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped tf_msg;
      tf_msg.header.stamp = stamp;
      tf_msg.header.frame_id = odom_frame_;
      tf_msg.child_frame_id = base_frame_;
      tf_msg.transform.translation.x = p.x();
      tf_msg.transform.translation.y = p.y();
      tf_msg.transform.translation.z = p.z();
      tf_msg.transform.rotation.x = q.x();
      tf_msg.transform.rotation.y = q.y();
      tf_msg.transform.rotation.z = q.z();
      tf_msg.transform.rotation.w = q.w();
      tf_broadcaster_->sendTransform(tf_msg);
    }
  }

  void publish_health(const builtin_interfaces::msg::Time& stamp) {
    const auto h = eskf_->health();
    strider_msgs::msg::EstimatorHealth msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = odom_frame_;
    msg.position_cov_trace = h.position_cov_trace;
    msg.max_position_std_m = h.max_position_std_m;
    msg.max_orientation_std_rad = h.max_orientation_std_rad;
    msg.slip_detected = h.slip_detected;
    msg.last_mahalanobis_dist = h.last_mahalanobis_dist;
    msg.gating_threshold = h.gating_threshold;
    msg.consecutive_rejections = h.consecutive_rejections;
    msg.total_updates = h.total_updates;
    msg.total_rejections = h.total_rejections;
    msg.degraded = h.degraded;
    health_pub_->publish(msg);
  }

  std::unique_ptr<Eskf> eskf_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::string odom_frame_;
  std::string base_frame_;
  bool publish_tf_{true};
  bool fuse_leg_yaw_{true};
  bool has_mission_enable_{false};
  bool motion_enabled_{true};
  bool has_imu_stamp_{false};
  double last_imu_stamp_sec_{0.0};

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<strider_msgs::msg::EstimatorHealth>::SharedPtr health_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr leg_odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr mission_enable_sub_;
};

}  // namespace strider::state_estimator

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<strider::state_estimator::StateEstimatorNode>());
  rclcpp::shutdown();
  return 0;
}
