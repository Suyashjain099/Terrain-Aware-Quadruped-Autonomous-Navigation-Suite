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

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace strider::elevation_map {

class ElevationMapNode final : public rclcpp::Node {
 public:
  ElevationMapNode()
      : Node("strider_elevation_map"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_) {
    ElevationMapConfig cfg;
    cfg.size_x_m = declare_parameter<double>("size_x_m", 12.0);
    cfg.size_y_m = declare_parameter<double>("size_y_m", 12.0);
    cfg.resolution_m = declare_parameter<double>("resolution_m", 0.20);
    cfg.min_rel_height_m = declare_parameter<double>("min_rel_height_m", -1.2);
    cfg.max_rel_height_m = declare_parameter<double>("max_rel_height_m", 1.6);
    cfg.measurement_var_m2 = declare_parameter<double>("measurement_var_m2", 0.0025);
    cfg.obstacle_height_margin_m = declare_parameter<double>("obstacle_height_margin_m", 0.35);
    cfg.process_noise_var_per_sec = declare_parameter<double>("process_noise_var_per_sec", 0.0005);

    map_frame_ = declare_parameter<std::string>("map_frame", "odom");
    cloud_topic_ = declare_parameter<std::string>("cloud_topic", "/lidar/points_faulted");
    min_sensor_range_m_ = declare_parameter<double>("min_sensor_range_m", 0.60);
    max_sensor_range_m_ = declare_parameter<double>("max_sensor_range_m", 6.0);
    map_ = std::make_unique<ElevationMap>(cfg);
    map_->reset(0.0, 0.0);

    const auto sensor_qos = rclcpp::SensorDataQoS();
    const auto reliable_qos = rclcpp::QoS(5).reliable();

    grid_pub_ =
        create_publisher<sensor_msgs::msg::PointCloud2>("/elevation_map/grid", reliable_qos);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/state_estimator/odom", reliable_qos,
        [this](const nav_msgs::msg::Odometry::ConstSharedPtr& msg) { handle_odom(*msg); });

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        cloud_topic_, sensor_qos,
        [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) { handle_cloud(*msg); });

    RCLCPP_INFO(get_logger(), "strider_elevation_map ready (%zux%zu cells @ %.2f m, frame=%s).",
                map_->size_x(), map_->size_y(), map_->resolution(), map_frame_.c_str());
  }

 private:
  void handle_odom(const nav_msgs::msg::Odometry& msg) {
    robot_x_ = msg.pose.pose.position.x;
    robot_y_ = msg.pose.pose.position.y;
    robot_z_ = msg.pose.pose.position.z;
    pose_z_var_ = std::clamp(msg.pose.covariance[14], 0.0, 0.04);
    map_->move_center(robot_x_, robot_y_);
    // Proprioceptive 4-foot kinematic contact anchor: the ground beneath the torso
    // and each foot (hip_x=0.24 m, hip_y=0.21 m) sits on the terrain surface, clearing
    // stale blind-spot dips inside min_sensor_range_m as the robot climbs slopes.
    const Eigen::Vector3d p_base(robot_x_, robot_y_, robot_z_);
    const Eigen::Quaterniond q_base(msg.pose.pose.orientation.w, msg.pose.pose.orientation.x,
                                    msg.pose.pose.orientation.y, msg.pose.pose.orientation.z);
    const Eigen::Matrix3d R_base = q_base.toRotationMatrix();
    map_->integrate_point(robot_x_, robot_y_, robot_z_, robot_z_, pose_z_var_);
    constexpr double kFootOffsets[4][2] = {
        {0.24, 0.21}, {0.24, -0.21}, {-0.24, 0.21}, {-0.24, -0.21}};
    for (const auto& off : kFootOffsets) {
      const Eigen::Vector3d p_foot = p_base + R_base * Eigen::Vector3d(off[0], off[1], 0.0);
      map_->integrate_point(p_foot.x(), p_foot.y(), p_foot.z(), robot_z_, pose_z_var_);
    }
  }

  void handle_cloud(const sensor_msgs::msg::PointCloud2& msg) {
    const double stamp_sec = rclcpp::Time(msg.header.stamp).seconds();
    if (has_last_cloud_stamp_ && stamp_sec > last_cloud_stamp_sec_) {
      map_->age(std::min(stamp_sec - last_cloud_stamp_sec_, 1.0));
    }
    last_cloud_stamp_sec_ = stamp_sec;
    has_last_cloud_stamp_ = true;

    geometry_msgs::msg::TransformStamped tf_msg;
    try {
      // Use exact cloud timestamp (never TimePointZero) to avoid smearing points during pitch/yaw
      const rclcpp::Time cloud_time(msg.header.stamp);
      tf_msg = tf_buffer_.lookupTransform(map_frame_, msg.header.frame_id, cloud_time,
                                          rclcpp::Duration::from_seconds(0.10));
    } catch (const tf2::TransformException& ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "TF lookup %s <- %s failed: %s",
                           map_frame_.c_str(), msg.header.frame_id.c_str(), ex.what());
      return;
    }

    const Eigen::Vector3d t(tf_msg.transform.translation.x, tf_msg.transform.translation.y,
                            tf_msg.transform.translation.z);
    const Eigen::Quaterniond q(tf_msg.transform.rotation.w, tf_msg.transform.rotation.x,
                               tf_msg.transform.rotation.y, tf_msg.transform.rotation.z);
    const Eigen::Matrix3d R = q.toRotationMatrix();

    sensor_msgs::PointCloud2ConstIterator<float> it_x(msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(msg, "z");

    const double min_r2 = min_sensor_range_m_ * min_sensor_range_m_;
    const double max_r2 = max_sensor_range_m_ * max_sensor_range_m_;
    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
      if (!std::isfinite(*it_x) || !std::isfinite(*it_y) || !std::isfinite(*it_z)) {
        continue;
      }
      // Self-filter & range gate: ignore robot body/leg returns and far-range tilt lever arm
      const double local_r2 = static_cast<double>((*it_x) * (*it_x) + (*it_y) * (*it_y));
      if (local_r2 < min_r2 || local_r2 > max_r2) {
        continue;
      }
      const Eigen::Vector3d p_map = R * Eigen::Vector3d(*it_x, *it_y, *it_z) + t;
      // Propagate tilt uncertainty lever-arm (sigma_z^2 += r^2 * sigma_tilt^2, ~2 deg std)
      // so rapid pitch transitions at ramp crests do not carve phantom dips into far-range cells.
      constexpr double kTiltVarRad2 = 0.0012;
      const double point_z_var = pose_z_var_ + local_r2 * kTiltVarRad2;
      map_->integrate_point(p_map.x(), p_map.y(), p_map.z(), robot_z_, point_z_var);
    }

    publish_grid(msg.header.stamp);
  }

  void publish_grid(const builtin_interfaces::msg::Time& stamp) {
    const std::size_t nx = map_->size_x();
    const std::size_t ny = map_->size_y();

    sensor_msgs::msg::PointCloud2 out;
    out.header.stamp = stamp;
    out.header.frame_id = map_frame_;
    out.width = static_cast<uint32_t>(nx);
    out.height = static_cast<uint32_t>(ny);
    out.is_dense = false;
    out.is_bigendian = false;

    sensor_msgs::PointCloud2Modifier mod(out);
    mod.setPointCloud2Fields(5, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
                             sensor_msgs::msg::PointField::FLOAT32, "z", 1,
                             sensor_msgs::msg::PointField::FLOAT32, "variance", 1,
                             sensor_msgs::msg::PointField::FLOAT32, "max_height", 1,
                             sensor_msgs::msg::PointField::FLOAT32);
    mod.resize(nx * ny);

    sensor_msgs::PointCloud2Iterator<float> ox(out, "x");
    sensor_msgs::PointCloud2Iterator<float> oy(out, "y");
    sensor_msgs::PointCloud2Iterator<float> oz(out, "z");
    sensor_msgs::PointCloud2Iterator<float> ovar(out, "variance");
    sensor_msgs::PointCloud2Iterator<float> omax(out, "max_height");

    const float nan = std::numeric_limits<float>::quiet_NaN();
    for (std::size_t iy = 0; iy < ny; ++iy) {
      for (std::size_t ix = 0; ix < nx; ++ix, ++ox, ++oy, ++oz, ++ovar, ++omax) {
        double wx = 0.0;
        double wy = 0.0;
        map_->grid_to_world(ix, iy, wx, wy);
        const ElevationCell& cell = map_->at_grid(ix, iy);
        *ox = static_cast<float>(wx);
        *oy = static_cast<float>(wy);
        if (cell.valid) {
          *oz = cell.mean;
          *ovar = cell.variance;
          *omax = cell.max_height;
        } else {
          *oz = nan;
          *ovar = nan;
          *omax = nan;
        }
      }
    }

    grid_pub_->publish(out);
  }

  std::unique_ptr<ElevationMap> map_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::string map_frame_;
  std::string cloud_topic_;
  double min_sensor_range_m_{0.60};
  double max_sensor_range_m_{6.0};

  double robot_x_{0.0};
  double robot_y_{0.0};
  double robot_z_{0.0};
  double pose_z_var_{0.0};
  bool has_last_cloud_stamp_{false};
  double last_cloud_stamp_sec_{0.0};

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr grid_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
};

}  // namespace strider::elevation_map

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<strider::elevation_map::ElevationMapNode>());
  rclcpp::shutdown();
  return 0;
}
