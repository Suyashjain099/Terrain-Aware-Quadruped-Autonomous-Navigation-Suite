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

#include "strider_mission/mission_fsm.hpp"
#include "strider_msgs/msg/estimator_health.hpp"
#include "strider_msgs/msg/mission_goal.hpp"
#include "strider_msgs/msg/mission_status.hpp"

#include <cmath>
#include <limits>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/bool.hpp"

namespace strider::mission {

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class MissionNode final : public rclcpp_lifecycle::LifecycleNode {
 public:
  MissionNode() : LifecycleNode("strider_mission") {}

  CallbackReturn on_configure(const rclcpp_lifecycle::State& /*state*/) override {
    MissionFsmConfig cfg;
    cfg.goal_tolerance_m = declare_parameter<double>("goal_tolerance_m", 0.35);
    cfg.wait_timeout_sec = declare_parameter<double>("wait_timeout_sec", 3.0);
    cfg.degraded_timeout_sec = declare_parameter<double>("degraded_timeout_sec", 5.0);
    cfg.max_replans = static_cast<uint32_t>(declare_parameter<int64_t>("max_replans", 5));
    cfg.slip_rejection_threshold =
        static_cast<uint32_t>(declare_parameter<int64_t>("slip_rejection_threshold", 3));
    cfg.fail_on_position_std_degraded =
        declare_parameter<bool>("fail_on_position_std_degraded", false);
    cfg.enable_backup_recovery = declare_parameter<bool>("enable_backup_recovery", true);
    cfg.backup_duration_sec = declare_parameter<double>("backup_duration_sec", 2.5);
    cfg.max_backups = static_cast<uint32_t>(declare_parameter<int64_t>("max_backups", 2));
    cfg.backup_trigger_replans =
        static_cast<uint32_t>(declare_parameter<int64_t>("backup_trigger_replans", 2));
    fsm_ = std::make_unique<MissionFsm>(cfg);

    const auto reliable_qos = rclcpp::QoS(10).reliable();
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", reliable_qos);
    enable_pub_ = create_publisher<std_msgs::msg::Bool>("/mission/enable", reliable_qos);
    backup_req_pub_ =
        create_publisher<std_msgs::msg::Bool>("/mission/backup_request", reliable_qos);
    goal_pub_ =
        create_publisher<geometry_msgs::msg::PoseStamped>("/mission/active_goal", reliable_qos);
    status_pub_ =
        create_publisher<strider_msgs::msg::MissionStatus>("/mission/status", reliable_qos);

    goal_sub_ = create_subscription<strider_msgs::msg::MissionGoal>(
        "/mission/goal", reliable_qos,
        [this](const strider_msgs::msg::MissionGoal::ConstSharedPtr& msg) {
          active_goal_ = msg->target_pose;
          active_goal_id_ = msg->goal_id;
          has_goal_ = true;
          new_goal_pending_ = true;
          RCLCPP_INFO(get_logger(), "Received MissionGoal '%s' -> (%.2f, %.2f)",
                      active_goal_id_.c_str(), active_goal_.pose.position.x,
                      active_goal_.pose.position.y);
        });

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/state_estimator/odom", reliable_qos,
        [this](const nav_msgs::msg::Odometry::ConstSharedPtr& msg) {
          robot_x_ = msg->pose.pose.position.x;
          robot_y_ = msg->pose.pose.position.y;
          has_odom_ = true;
        });

    health_sub_ = create_subscription<strider_msgs::msg::EstimatorHealth>(
        "/estimator/health", reliable_qos,
        [this](const strider_msgs::msg::EstimatorHealth::ConstSharedPtr& msg) {
          slip_detected_ = msg->slip_detected;
          consecutive_rejections_ = msg->consecutive_rejections;
          estimator_degraded_ = msg->degraded;
        });

    blocked_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/planner/path_blocked", reliable_qos,
        [this](const std_msgs::msg::Bool::ConstSharedPtr& msg) { path_blocked_ = msg->data; });

    planner_cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/planner/cmd_vel", reliable_qos,
        [this](const geometry_msgs::msg::Twist::ConstSharedPtr& msg) { latest_cmd_ = *msg; });

    backup_cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/planner/backup_cmd_vel", reliable_qos,
        [this](const geometry_msgs::msg::Twist::ConstSharedPtr& msg) {
          latest_backup_cmd_ = *msg;
        });

    RCLCPP_INFO(get_logger(), "strider_mission configured.");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State& /*state*/) override {
    cmd_pub_->on_activate();
    enable_pub_->on_activate();
    backup_req_pub_->on_activate();
    goal_pub_->on_activate();
    status_pub_->on_activate();
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { tick(); });
    RCLCPP_INFO(get_logger(), "strider_mission activated.");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& /*state*/) override {
    timer_.reset();
    publish_stop();
    cmd_pub_->on_deactivate();
    enable_pub_->on_deactivate();
    backup_req_pub_->on_deactivate();
    goal_pub_->on_deactivate();
    status_pub_->on_deactivate();
    RCLCPP_INFO(get_logger(), "strider_mission deactivated (motion halted).");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& /*state*/) override {
    timer_.reset();
    goal_sub_.reset();
    odom_sub_.reset();
    health_sub_.reset();
    blocked_sub_.reset();
    planner_cmd_sub_.reset();
    backup_cmd_sub_.reset();
    cmd_pub_.reset();
    enable_pub_.reset();
    backup_req_pub_.reset();
    goal_pub_.reset();
    status_pub_.reset();
    fsm_.reset();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State& /*state*/) override {
    timer_.reset();
    return CallbackReturn::SUCCESS;
  }

 private:
  void publish_stop() {
    geometry_msgs::msg::Twist zero;
    std_msgs::msg::Bool en;
    en.data = false;
    if (cmd_pub_->is_activated()) {
      cmd_pub_->publish(zero);
    }
    if (enable_pub_->is_activated()) {
      enable_pub_->publish(en);
    }
    if (backup_req_pub_->is_activated()) {
      backup_req_pub_->publish(en);
    }
  }

  void tick() {
    const double dist = (has_goal_ && has_odom_)
                            ? std::hypot(active_goal_.pose.position.x - robot_x_,
                                         active_goal_.pose.position.y - robot_y_)
                            : std::numeric_limits<double>::infinity();

    MissionInputs in;
    in.now_sec = now().seconds();
    in.has_goal = has_goal_;
    in.new_goal = new_goal_pending_;
    in.distance_to_goal_m = dist;
    in.path_blocked = path_blocked_;
    in.slip_detected = slip_detected_;
    in.consecutive_rejections = consecutive_rejections_;
    in.estimator_degraded = estimator_degraded_;
    new_goal_pending_ = false;

    const MissionOutputs out = fsm_->step(in);

    if (out.goal_completed) {
      has_goal_ = false;
      RCLCPP_INFO(get_logger(), "MissionGoal '%s' reached!", active_goal_id_.c_str());
    }

    if (has_goal_) {
      goal_pub_->publish(active_goal_);
    }

    std_msgs::msg::Bool backup_msg;
    backup_msg.data = out.request_backup;
    backup_req_pub_->publish(backup_msg);

    // Keep estimator motion flag true while reversing so ZUPT does not fight backup recovery.
    std_msgs::msg::Bool enable_msg;
    enable_msg.data = out.allow_motion || out.request_backup;
    enable_pub_->publish(enable_msg);

    if (out.allow_motion) {
      cmd_pub_->publish(latest_cmd_);
    } else if (out.request_backup) {
      cmd_pub_->publish(latest_backup_cmd_);
    } else {
      geometry_msgs::msg::Twist zero;
      cmd_pub_->publish(zero);
    }

    strider_msgs::msg::MissionStatus status;
    status.header.stamp = now();
    status.header.frame_id = "odom";
    status.state = static_cast<uint8_t>(out.state);
    status.active_goal_id = active_goal_id_;
    status.distance_remaining_m = std::isfinite(dist) ? static_cast<float>(dist) : -1.0F;
    status.replan_count = out.replan_count;
    status.detail = out.detail;
    status_pub_->publish(status);
  }

  std::unique_ptr<MissionFsm> fsm_;
  geometry_msgs::msg::PoseStamped active_goal_{};
  geometry_msgs::msg::Twist latest_cmd_{};
  geometry_msgs::msg::Twist latest_backup_cmd_{};
  std::string active_goal_id_;

  double robot_x_{0.0};
  double robot_y_{0.0};
  bool has_odom_{false};
  bool has_goal_{false};
  bool new_goal_pending_{false};
  bool path_blocked_{false};
  bool slip_detected_{false};
  uint32_t consecutive_rejections_{0};
  bool estimator_degraded_{false};

  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr enable_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr backup_req_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp_lifecycle::LifecyclePublisher<strider_msgs::msg::MissionStatus>::SharedPtr status_pub_;

  rclcpp::Subscription<strider_msgs::msg::MissionGoal>::SharedPtr goal_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<strider_msgs::msg::EstimatorHealth>::SharedPtr health_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr blocked_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr planner_cmd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr backup_cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace strider::mission

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<strider::mission::MissionNode>();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
