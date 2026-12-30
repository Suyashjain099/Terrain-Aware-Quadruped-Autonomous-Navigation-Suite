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

#ifndef STRIDER_FAULT_INJECTOR__FAULT_ENGINE_HPP_
#define STRIDER_FAULT_INJECTOR__FAULT_ENGINE_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <random>

namespace strider::fault_injector {

/// Fault identifiers matching strider_msgs/msg/FaultEvent constants.
enum class FaultType : uint8_t {
  kNone = 0,
  kFootSlip = 1,
  kImuGyroDrift = 2,
  kLidarDropout = 3,
  kDepthDropout = 4,
  kDynamicObstacle = 5,
};

inline constexpr std::size_t kNumFaultTypes = 6;

/// Configuration for baseline (fault-free) sensor noise on leg odometry.
struct BaselineNoiseConfig {
  double linear_vel_stddev_mps{0.015};
  double yaw_rate_stddev_rps{0.01};
  double max_gyro_bias_radps{0.5};
  uint64_t seed{42};
};

/// Command describing a deterministic fault injection request.
struct FaultSpec {
  FaultType type{FaultType::kNone};
  bool enable{false};
  double magnitude{0.0};
  double duration_sec{0.0};  ///< <= 0 means persistent until cleared.
  uint64_t seed{0};
};

/// Minimal 3D vector (zero external dependencies).
struct Vec3 {
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

/// Minimal IMU sample passed through the fault engine.
struct ImuSample {
  Vec3 gyro{};
  Vec3 accel{};
};

/// Minimal planar/3D odometry sample used to synthesize noisy/slipping leg odometry.
struct OdomSample {
  Vec3 position{};
  Vec3 linear_vel{};
  double yaw{0.0};
  double yaw_rate{0.0};
};

/// Active state snapshot for one fault channel.
struct FaultChannelState {
  bool active{false};
  double magnitude{0.0};
  double start_time_sec{0.0};
  double end_time_sec{0.0};  ///< <= 0 means no expiry.
  uint64_t seed{0};
};

/**
 * @brief Deterministic, ROS-free fault injection engine.
 *
 * Uses per-channel std::mt19937_64 PRNGs seeded from FaultSpec::seed so every
 * simulation test can be replayed identically. Hot-path methods perform zero
 * dynamic heap allocation.
 */
class FaultEngine {
 public:
  explicit FaultEngine(const BaselineNoiseConfig& baseline_cfg = {});

  /// Configure or toggle a fault channel at the given simulation timestamp.
  bool apply_command(const FaultSpec& spec, double sim_time_sec);

  /// Deactivate all faults and reset accumulated slip/drift state.
  void clear_all();

  /// Expire any timed faults that have passed their end time.
  /// Returns an array marking which FaultType indices expired on this tick.
  std::array<bool, kNumFaultTypes> expire_faults(double sim_time_sec);

  /// Return whether a specific fault channel is currently active.
  bool is_active(FaultType type) const;

  /// Read-only access to a fault channel state.
  const FaultChannelState& channel(FaultType type) const;

  /// Current accumulated IMU gyro bias vector (rad/s).
  Vec3 gyro_bias() const {
    return gyro_bias_;
  }

  /// Current accumulated foot-slip position offset (meters).
  Vec3 slip_offset() const {
    return slip_offset_;
  }

  /// Apply active IMU gyro bias drift fault to a raw IMU sample.
  ImuSample process_imu(const ImuSample& raw, double dt_sec);

  /// Synthesize noisy kinematic leg odometry from ground-truth motion and apply
  /// foot-slip outlier bursts when FaultType::kFootSlip is active.
  OdomSample process_leg_odom(const OdomSample& truth, double dt_sec);

  /// Return true if the current LiDAR scan should be dropped.
  bool should_drop_lidar();

  /// Return true if the current depth frame should be dropped.
  bool should_drop_depth();

  /// Validate that a numeric fault type maps to a known FaultType enum value.
  static bool is_valid_type(uint8_t raw_type);

 private:
  static std::size_t to_index(FaultType type);
  static bool sample_dropout(double magnitude, std::mt19937_64& rng);

  BaselineNoiseConfig baseline_cfg_{};
  std::array<FaultChannelState, kNumFaultTypes> channels_{};
  std::array<std::mt19937_64, kNumFaultTypes> rngs_{};
  std::mt19937_64 baseline_rng_{};

  Vec3 gyro_bias_{};
  Vec3 slip_offset_{};
};

}  // namespace strider::fault_injector

#endif  // STRIDER_FAULT_INJECTOR__FAULT_ENGINE_HPP_
