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

#include "strider_msgs/msg/traversability_stats.hpp"
#include "strider_traversability/traversability_analyzer.hpp"

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace strider::traversability {

class TraversabilityNode final : public rclcpp::Node {
 public:
  TraversabilityNode() : Node("strider_traversability") {
    TraversabilityConfig cfg;
    cfg.neighbor_radius = static_cast<int>(declare_parameter<int64_t>("neighbor_radius", 1));
    cfg.min_neighbors = static_cast<std::size_t>(declare_parameter<int64_t>("min_neighbors", 4));
    cfg.max_safe_slope_rad = declare_parameter<double>("max_safe_slope_rad", 0.24);
    cfg.max_slope_rad = declare_parameter<double>("max_slope_rad", 0.35);
    cfg.max_safe_roughness_m = declare_parameter<double>("max_safe_roughness_m", 0.03);
    cfg.max_roughness_m = declare_parameter<double>("max_roughness_m", 0.08);
    cfg.max_safe_step_m = declare_parameter<double>("max_safe_step_m", 0.08);
    cfg.max_step_m = declare_parameter<double>("max_step_m", 0.14);
    cfg.max_obstacle_height_m = declare_parameter<double>("max_obstacle_height_m", 0.30);
    cfg.enable_outlier_filter = declare_parameter<bool>("enable_outlier_filter", true);
    cfg.outlier_height_threshold_m = declare_parameter<double>("outlier_height_threshold_m", 0.10);
    cfg.outlier_min_neighbors =
        static_cast<std::size_t>(declare_parameter<int64_t>("outlier_min_neighbors", 5));
    cfg.enable_cliff_detection = declare_parameter<bool>("enable_cliff_detection", true);
    cfg.cliff_shadow_search_cells =
        static_cast<int>(declare_parameter<int64_t>("cliff_shadow_search_cells", 10));
    cfg.cliff_drop_threshold_m = declare_parameter<double>("cliff_drop_threshold_m", 0.25);
    cfg.cliff_min_slope = declare_parameter<double>("cliff_min_slope", 0.36);
    resolution_m_ = declare_parameter<double>("resolution_m", 0.20);
    cfg.resolution_m = resolution_m_;

    analyzer_ = std::make_unique<TraversabilityAnalyzer>(cfg);

    const auto reliable_qos = rclcpp::QoS(5).reliable();
    costmap_pub_ =
        create_publisher<nav_msgs::msg::OccupancyGrid>("/traversability/costmap", reliable_qos);
    stats_pub_ = create_publisher<strider_msgs::msg::TraversabilityStats>("/traversability/stats",
                                                                          reliable_qos);

    grid_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/elevation_map/grid", reliable_qos,
        [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) { handle_grid(*msg); });

    RCLCPP_INFO(get_logger(), "strider_traversability ready (max_slope=%.2f rad, max_step=%.2f m).",
                cfg.max_slope_rad, cfg.max_step_m);
  }

 private:
  void handle_grid(const sensor_msgs::msg::PointCloud2& msg) {
    const std::size_t nx = msg.width;
    const std::size_t ny = msg.height;
    const std::size_t total = nx * ny;
    if (total == 0) {
      return;
    }

    input_buf_.resize(total);
    sensor_msgs::PointCloud2ConstIterator<float> ix(msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iy(msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iz(msg, "z");
    sensor_msgs::PointCloud2ConstIterator<float> ivar(msg, "variance");
    sensor_msgs::PointCloud2ConstIterator<float> imax(msg, "max_height");

    for (std::size_t i = 0; i < total; ++i, ++ix, ++iy, ++iz, ++ivar, ++imax) {
      InputCell& c = input_buf_[i];
      c.x = *ix;
      c.y = *iy;
      c.height = *iz;
      c.variance = *ivar;
      c.max_height = *imax;
      c.valid = std::isfinite(*iz);
    }

    const TraversabilitySummary stats = analyzer_->analyze(input_buf_, nx, ny, output_buf_);

    // Publish standard OccupancyGrid for RViz2 & strider_planner (M5)
    nav_msgs::msg::OccupancyGrid grid;
    grid.header = msg.header;
    grid.info.resolution = static_cast<float>(resolution_m_);
    grid.info.width = static_cast<uint32_t>(nx);
    grid.info.height = static_cast<uint32_t>(ny);
    grid.info.origin.position.x = static_cast<double>(input_buf_[0].x) - 0.5 * resolution_m_;
    grid.info.origin.position.y = static_cast<double>(input_buf_[0].y) - 0.5 * resolution_m_;
    grid.info.origin.orientation.w = 1.0;
    grid.data.resize(total);
    for (std::size_t i = 0; i < total; ++i) {
      grid.data[i] = output_buf_[i].cost;
    }
    costmap_pub_->publish(grid);

    strider_msgs::msg::TraversabilityStats stats_msg;
    stats_msg.header = msg.header;
    stats_msg.total_cells = stats.total_cells;
    stats_msg.safe_cells = stats.safe_cells;
    stats_msg.caution_cells = stats.caution_cells;
    stats_msg.untraversable_cells = stats.untraversable_cells;
    stats_msg.unknown_cells = stats.unknown_cells;
    stats_msg.safe_ratio = stats.safe_ratio;
    stats_msg.mean_slope_rad = stats.mean_slope_rad;
    stats_msg.max_slope_rad = stats.max_slope_rad;
    stats_msg.mean_roughness_m = stats.mean_roughness_m;
    stats_msg.max_step_height_m = stats.max_step_height_m;
    stats_msg.compute_time_ms = stats.compute_time_ms;
    stats_pub_->publish(stats_msg);
  }

  std::unique_ptr<TraversabilityAnalyzer> analyzer_;
  double resolution_m_{0.20};
  std::vector<InputCell> input_buf_;
  std::vector<TraversabilityCell> output_buf_;

  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_pub_;
  rclcpp::Publisher<strider_msgs::msg::TraversabilityStats>::SharedPtr stats_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr grid_sub_;
};

}  // namespace strider::traversability

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<strider::traversability::TraversabilityNode>());
  rclcpp::shutdown();
  return 0;
}
