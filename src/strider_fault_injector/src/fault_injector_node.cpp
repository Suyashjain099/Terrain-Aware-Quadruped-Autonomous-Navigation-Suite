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
#include "strider_msgs/msg/fault_event.hpp"
#include "strider_msgs/srv/clear_faults.hpp"
#include "strider_msgs/srv/inject_fault.hpp"

#include <cmath>
#include <memory>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace strider::fault_injector {

namespace {

double quaternion_to_yaw(double x, double y, double z, double w) {
  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  return std::atan2(siny_cosp, cosy_cosp);
}

std::string fault_name(FaultType type) {
  switch (type) {
    case FaultType::kFootSlip:
      return "foot_slip";
    case FaultType::kImuGyroDrift:
      return "imu_gyro_drift";
    case FaultType::kLidarDropout:
      return "lidar_dropout";
    case FaultType::kDepthDropout:
      return "depth_dropout";
    case FaultType::kDynamicObstacle:
      return "dynamic_obstacle";
    case FaultType::kNone:
    default:
      return "none";
  }
}

}  // namespace

class FaultInjectorNode final : public rclcpp::Node {
 public:
  FaultInjectorNode() : Node("strider_fault_injector") {
    BaselineNoiseConfig cfg;
    cfg.linear_vel_stddev_mps = declare_parameter<double>("baseline_vel_stddev_mps", 0.015);
    cfg.yaw_rate_stddev_rps = declare_parameter<double>("baseline_yaw_rate_stddev_rps", 0.01);
    cfg.max_gyro_bias_radps = declare_parameter<double>("max_gyro_bias_radps", 0.5);
    cfg.seed = static_cast<uint64_t>(declare_parameter<int64_t>("baseline_seed", 42));
    engine_ = std::make_unique<FaultEngine>(cfg);

    const auto sensor_qos = rclcpp::SensorDataQoS();
    const auto reliable_qos = rclcpp::QoS(10).reliable();

    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data", sensor_qos);
    lidar_pub_ =
        create_publisher<sensor_msgs::msg::PointCloud2>("/lidar/points_faulted", sensor_qos);
    depth_pub_ =
        create_publisher<sensor_msgs::msg::Image>("/camera/depth/image_faulted", sensor_qos);
    leg_odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/leg_odom", reliable_qos);
    event_pub_ =
        create_publisher<strider_msgs::msg::FaultEvent>("/fault_injector/events", reliable_qos);

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "/imu/data_raw", sensor_qos,
        [this](const sensor_msgs::msg::Imu::ConstSharedPtr& msg) { handle_imu(*msg); });

    lidar_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/lidar/points", sensor_qos,
        [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) { handle_lidar(*msg); });

    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
        "/camera/depth/image_raw", sensor_qos,
        [this](const sensor_msgs::msg::Image::ConstSharedPtr& msg) { handle_depth(*msg); });

    gt_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/ground_truth/odom", reliable_qos,
        [this](const nav_msgs::msg::Odometry::ConstSharedPtr& msg) { handle_odom(*msg); });

    inject_srv_ = create_service<strider_msgs::srv::InjectFault>(
        "/fault_injector/inject",
        [this](const std::shared_ptr<strider_msgs::srv::InjectFault::Request> req,
               std::shared_ptr<strider_msgs::srv::InjectFault::Response> res) {
          handle_inject(req, res);
        });

    clear_srv_ = create_service<strider_msgs::srv::ClearFaults>(
        "/fault_injector/clear",
        [this](const std::shared_ptr<strider_msgs::srv::ClearFaults::Request> /*req*/,
               std::shared_ptr<strider_msgs::srv::ClearFaults::Response> res) {
          handle_clear(res);
        });

    expiry_timer_ =
        create_wall_timer(std::chrono::milliseconds(100), [this]() { check_expiries(); });

    RCLCPP_INFO(get_logger(), "strider_fault_injector ready (seed=%lu).",
                static_cast<unsigned long>(cfg.seed));
  }

 private:
  void publish_event(FaultType type, bool active, double magnitude, uint64_t seed,
                     const std::string& description) {
    strider_msgs::msg::FaultEvent event;
    event.header.stamp = now();
    event.fault_type = static_cast<uint8_t>(type);
    event.active = active;
    event.magnitude = magnitude;
    event.seed = seed;
    event.description = description;
    event_pub_->publish(event);
  }

  void check_expiries() {
    const double t = now().seconds();
    const auto expired = engine_->expire_faults(t);
    for (std::size_t i = 1; i < kNumFaultTypes; ++i) {
      if (expired[i]) {
        const auto type = static_cast<FaultType>(i);
        publish_event(type, false, 0.0, 0, fault_name(type) + " expired");
        RCLCPP_INFO(get_logger(), "Fault %s expired at t=%.2f s", fault_name(type).c_str(), t);
      }
    }
  }

  void handle_imu(const sensor_msgs::msg::Imu& msg) {
    const double stamp_sec = rclcpp::Time(msg.header.stamp).seconds();
    double dt = 0.01;
    if (last_imu_stamp_sec_ > 0.0 && stamp_sec > last_imu_stamp_sec_) {
      dt = std::min(stamp_sec - last_imu_stamp_sec_, 0.2);
    }
    last_imu_stamp_sec_ = stamp_sec;

    ImuSample raw;
    raw.gyro = {msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z};
    raw.accel = {msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z};

    const ImuSample faulted = engine_->process_imu(raw, dt);
    sensor_msgs::msg::Imu out = msg;
    out.angular_velocity.x = faulted.gyro.x;
    out.angular_velocity.y = faulted.gyro.y;
    out.angular_velocity.z = faulted.gyro.z;
    imu_pub_->publish(out);
  }

  void handle_lidar(const sensor_msgs::msg::PointCloud2& msg) {
    if (engine_->should_drop_lidar()) {
      return;
    }
    lidar_pub_->publish(msg);
  }

  void handle_depth(const sensor_msgs::msg::Image& msg) {
    if (engine_->should_drop_depth()) {
      return;
    }
    depth_pub_->publish(msg);
  }

  void handle_odom(const nav_msgs::msg::Odometry& msg) {
    const double stamp_sec = rclcpp::Time(msg.header.stamp).seconds();
    double dt = 0.02;
    if (last_odom_stamp_sec_ > 0.0 && stamp_sec > last_odom_stamp_sec_) {
      dt = std::min(stamp_sec - last_odom_stamp_sec_, 0.2);
    }
    last_odom_stamp_sec_ = stamp_sec;

    OdomSample truth;
    truth.position = {msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z};
    truth.linear_vel = {msg.twist.twist.linear.x, msg.twist.twist.linear.y,
                        msg.twist.twist.linear.z};
    truth.yaw = quaternion_to_yaw(msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
                                  msg.pose.pose.orientation.z, msg.pose.pose.orientation.w);
    truth.yaw_rate = msg.twist.twist.angular.z;

    const OdomSample leg = engine_->process_leg_odom(truth, dt);

    nav_msgs::msg::Odometry out = msg;
    out.header.frame_id = "odom";
    out.child_frame_id = "base_footprint";
    out.pose.pose.position.x = leg.position.x;
    out.pose.pose.position.y = leg.position.y;
    out.twist.twist.linear.x = leg.linear_vel.x;
    out.twist.twist.linear.y = leg.linear_vel.y;
    out.twist.twist.angular.z = leg.yaw_rate;
    leg_odom_pub_->publish(out);
  }

  void handle_inject(const std::shared_ptr<strider_msgs::srv::InjectFault::Request> req,
                     std::shared_ptr<strider_msgs::srv::InjectFault::Response> res) {
    if (!FaultEngine::is_valid_type(req->fault_type)) {
      res->success = false;
      res->message = "Invalid fault_type";
      return;
    }

    FaultSpec spec;
    spec.type = static_cast<FaultType>(req->fault_type);
    spec.enable = req->enable;
    spec.magnitude = req->magnitude;
    spec.duration_sec = req->duration_sec;
    spec.seed = req->seed;

    const bool ok = engine_->apply_command(spec, now().seconds());
    res->success = ok;
    res->message = (spec.enable ? "Enabled " : "Disabled ") + fault_name(spec.type);
    publish_event(spec.type, spec.enable, spec.magnitude, spec.seed, res->message);
    RCLCPP_INFO(get_logger(), "%s (mag=%.3f, dur=%.2f s, seed=%lu)", res->message.c_str(),
                spec.magnitude, spec.duration_sec, static_cast<unsigned long>(spec.seed));
  }

  void handle_clear(std::shared_ptr<strider_msgs::srv::ClearFaults::Response> res) {
    engine_->clear_all();
    res->success = true;
    res->message = "Cleared all active faults";
    publish_event(FaultType::kNone, false, 0.0, 0, res->message);
    RCLCPP_INFO(get_logger(), "%s", res->message.c_str());
  }

  std::unique_ptr<FaultEngine> engine_;
  double last_imu_stamp_sec_{0.0};
  double last_odom_stamp_sec_{0.0};

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr leg_odom_pub_;
  rclcpp::Publisher<strider_msgs::msg::FaultEvent>::SharedPtr event_pub_;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr gt_odom_sub_;

  rclcpp::Service<strider_msgs::srv::InjectFault>::SharedPtr inject_srv_;
  rclcpp::Service<strider_msgs::srv::ClearFaults>::SharedPtr clear_srv_;
  rclcpp::TimerBase::SharedPtr expiry_timer_;
};

}  // namespace strider::fault_injector

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<strider::fault_injector::FaultInjectorNode>());
  rclcpp::shutdown();
  return 0;
}
