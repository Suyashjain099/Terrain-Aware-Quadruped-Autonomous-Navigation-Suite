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
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"

namespace strider::planner {

namespace {

double quaternion_to_yaw(double x, double y, double z, double w) {
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

}  // namespace

class PlannerNode final : public rclcpp::Node {
 public:
  PlannerNode() : Node("strider_planner") {
    AStarConfig astar_cfg;
    astar_cfg.lethal_cost = static_cast<int8_t>(declare_parameter<int64_t>("lethal_cost", 90));
    astar_cfg.unknown_cost = static_cast<int32_t>(declare_parameter<int64_t>("unknown_cost", 18));
    astar_cfg.risk_weight = declare_parameter<double>("risk_weight", 4.0);
    astar_cfg.inflation_radius_m = declare_parameter<double>("inflation_radius_m", 0.35);
    planner_ = std::make_unique<AStarPlanner>(astar_cfg);

    LocalControllerConfig ctrl_cfg;
    ctrl_cfg.max_vx_mps = declare_parameter<double>("max_vx_mps", 0.55);
    ctrl_cfg.max_wz_rps = declare_parameter<double>("max_wz_rps", 0.90);
    ctrl_cfg.lookahead_dist_m = declare_parameter<double>("lookahead_dist_m", 1.2);
    ctrl_cfg.goal_tolerance_m = declare_parameter<double>("goal_tolerance_m", 0.35);
    goal_tolerance_m_ = ctrl_cfg.goal_tolerance_m;
    ctrl_cfg.lethal_cost = astar_cfg.lethal_cost;
    ctrl_cfg.backup_speed_mps = declare_parameter<double>("backup_speed_mps", 0.25);
    ctrl_cfg.backup_check_dist_m = declare_parameter<double>("backup_check_dist_m", 0.95);
    controller_ = std::make_unique<LocalController>(ctrl_cfg);

    const auto reliable_qos = rclcpp::QoS(10).reliable();

    path_pub_ = create_publisher<nav_msgs::msg::Path>("/planner/path", reliable_qos);
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/planner/cmd_vel", reliable_qos);
    backup_cmd_pub_ =
        create_publisher<geometry_msgs::msg::Twist>("/planner/backup_cmd_vel", reliable_qos);
    latency_pub_ = create_publisher<std_msgs::msg::Float32>("/planner/latency_ms", reliable_qos);
    blocked_pub_ = create_publisher<std_msgs::msg::Bool>("/planner/path_blocked", reliable_qos);

    costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/traversability/costmap", reliable_qos,
        [this](const nav_msgs::msg::OccupancyGrid::ConstSharedPtr& msg) { handle_costmap(*msg); });

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/state_estimator/odom", reliable_qos,
        [this](const nav_msgs::msg::Odometry::ConstSharedPtr& msg) { handle_odom(*msg); });

    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/mission/active_goal", reliable_qos,
        [this](const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg) { handle_goal(*msg); });

    enable_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/mission/enable", reliable_qos,
        [this](const std_msgs::msg::Bool::ConstSharedPtr& msg) { enabled_ = msg->data; });

    backup_req_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/mission/backup_request", reliable_qos,
        [this](const std_msgs::msg::Bool::ConstSharedPtr& msg) { backup_requested_ = msg->data; });

    replan_timer_ =
        create_wall_timer(std::chrono::milliseconds(500), [this]() { run_global_plan(); });
    control_timer_ =
        create_wall_timer(std::chrono::milliseconds(50), [this]() { run_local_control(); });

    RCLCPP_INFO(get_logger(), "strider_planner ready (risk_weight=%.1f, inflation=%.2f m).",
                astar_cfg.risk_weight, astar_cfg.inflation_radius_m);
  }

 private:
  void handle_costmap(const nav_msgs::msg::OccupancyGrid& msg) {
    costmap_.width = msg.info.width;
    costmap_.height = msg.info.height;
    costmap_.resolution = msg.info.resolution;
    costmap_.origin_x = msg.info.origin.position.x;
    costmap_.origin_y = msg.info.origin.position.y;
    costmap_.data = msg.data;
    frame_id_ = msg.header.frame_id;
    has_costmap_ = true;
  }

  void handle_odom(const nav_msgs::msg::Odometry& msg) {
    pose_.x = msg.pose.pose.position.x;
    pose_.y = msg.pose.pose.position.y;
    pose_.yaw = quaternion_to_yaw(msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
                                  msg.pose.pose.orientation.z, msg.pose.pose.orientation.w);
    has_odom_ = true;
  }

  void handle_goal(const geometry_msgs::msg::PoseStamped& msg) {
    goal_.x = msg.pose.position.x;
    goal_.y = msg.pose.position.y;
    has_goal_ = true;
    run_global_plan();
  }

  void publish_blocked(bool blocked) {
    std_msgs::msg::Bool msg;
    msg.data = blocked;
    blocked_pub_->publish(msg);
  }

  bool is_obstructed_goal_stop(const ControlOutput& ctrl) const {
    return ctrl.goal_reached &&
           std::hypot(goal_.x - pose_.x, goal_.y - pose_.y) > goal_tolerance_m_;
  }

  void run_global_plan() {
    if (!has_odom_ || !has_costmap_ || !has_goal_) {
      return;
    }

    const PlanResult res = planner_->plan(costmap_, {pose_.x, pose_.y}, goal_);
    std_msgs::msg::Float32 lat;
    lat.data = static_cast<float>(res.compute_time_ms);
    latency_pub_->publish(lat);

    if (!res.success) {
      active_path_.clear();
      publish_blocked(true);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1500, "No traversable A* path found.");
      return;
    }

    active_path_ = res.path;
    // Only clear blocked if the local controller actually has a collision-free command
    // (prevents 500 ms global/local flicker deadlock while paused in front of a blocker).
    const ControlOutput check_ctrl =
        controller_->compute_command(pose_, prev_cmd_, active_path_, costmap_);
    publish_blocked(check_ctrl.blocked || is_obstructed_goal_stop(check_ctrl));

    nav_msgs::msg::Path path_msg;
    path_msg.header.stamp = now();
    path_msg.header.frame_id = frame_id_;
    path_msg.poses.reserve(active_path_.size());
    for (const auto& pt : active_path_) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path_msg.header;
      ps.pose.position.x = pt.x;
      ps.pose.position.y = pt.y;
      ps.pose.orientation.w = 1.0;
      path_msg.poses.push_back(ps);
    }
    path_pub_->publish(path_msg);
  }

  void run_local_control() {
    geometry_msgs::msg::Twist cmd_msg;
    geometry_msgs::msg::Twist backup_msg;

    if (backup_requested_ && has_odom_ && has_costmap_) {
      // Hold forward command at zero while reversing so resuming starts cleanly from rest.
      prev_cmd_ = {};
      cmd_pub_->publish(cmd_msg);

      const ControlOutput backup = controller_->compute_backup_command(pose_, costmap_);
      if (backup.blocked) {
        prev_backup_cmd_ = {};
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1500,
                             "Backup recovery aborted: rear corridor blocked or unknown.");
      } else {
        constexpr double kMaxDvPerTick = 0.04;
        const double dv =
            std::clamp(backup.cmd.vx - prev_backup_cmd_.vx, -kMaxDvPerTick, kMaxDvPerTick);
        prev_backup_cmd_.vx += dv;
        prev_backup_cmd_.wz = 0.0;
      }
      backup_msg.linear.x = prev_backup_cmd_.vx;
      backup_cmd_pub_->publish(backup_msg);
      return;
    }

    prev_backup_cmd_ = {};
    backup_cmd_pub_->publish(backup_msg);

    if (!enabled_ || !has_odom_ || !has_goal_ || active_path_.empty()) {
      prev_cmd_ = {};
      cmd_pub_->publish(cmd_msg);
      return;
    }

    const ControlOutput ctrl =
        controller_->compute_command(pose_, prev_cmd_, active_path_, costmap_);
    if (is_obstructed_goal_stop(ctrl)) {
      publish_blocked(true);
      prev_cmd_ = {};
      cmd_pub_->publish(cmd_msg);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Exact goal (%.2f, %.2f) is obstructed; stopped at nearest free cell.",
                           goal_.x, goal_.y);
      return;
    }
    if (ctrl.blocked) {
      publish_blocked(true);
      prev_cmd_ = {};
      cmd_pub_->publish(cmd_msg);
      const double now_sec = now().seconds();
      if ((now_sec - last_emergency_replan_sec_) >= 0.25) {
        last_emergency_replan_sec_ = now_sec;
        run_global_plan();
      }
      return;
    }

    // Smooth acceleration slew-rate limit prevents harsh step impulses on Gazebo/hardware
    constexpr double kMaxDvPerTick = 0.04;
    constexpr double kMaxDwPerTick = 0.08;
    const double dv = std::clamp(ctrl.cmd.vx - prev_cmd_.vx, -kMaxDvPerTick, kMaxDvPerTick);
    const double dw = std::clamp(ctrl.cmd.wz - prev_cmd_.wz, -kMaxDwPerTick, kMaxDwPerTick);
    prev_cmd_.vx += dv;
    prev_cmd_.wz += dw;

    publish_blocked(false);
    cmd_msg.linear.x = prev_cmd_.vx;
    cmd_msg.angular.z = prev_cmd_.wz;
    cmd_pub_->publish(cmd_msg);
  }

  std::unique_ptr<AStarPlanner> planner_;
  std::unique_ptr<LocalController> controller_;

  Costmap2D costmap_{};
  Pose2D pose_{};
  Twist2D prev_cmd_{};
  Twist2D prev_backup_cmd_{};
  Point2D goal_{};
  std::vector<Point2D> active_path_;
  std::string frame_id_{"odom"};

  bool has_costmap_{false};
  bool has_odom_{false};
  bool has_goal_{false};
  bool enabled_{false};
  bool backup_requested_{false};
  double goal_tolerance_m_{0.35};
  double last_emergency_replan_sec_{-1.0};

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr backup_cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr latency_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr blocked_pub_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr backup_req_sub_;

  rclcpp::TimerBase::SharedPtr replan_timer_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace strider::planner

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<strider::planner::PlannerNode>());
  rclcpp::shutdown();
  return 0;
}
