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

#include <algorithm>
#include <cmath>

namespace strider::fault_injector {

FaultEngine::FaultEngine(const BaselineNoiseConfig& baseline_cfg)
    : baseline_cfg_(baseline_cfg), baseline_rng_(baseline_cfg.seed) {
  for (std::size_t i = 0; i < kNumFaultTypes; ++i) {
    rngs_[i].seed(baseline_cfg.seed + i + 1);
  }
}

bool FaultEngine::is_valid_type(uint8_t raw_type) {
  return raw_type >= static_cast<uint8_t>(FaultType::kFootSlip) &&
         raw_type <= static_cast<uint8_t>(FaultType::kDynamicObstacle);
}

std::size_t FaultEngine::to_index(FaultType type) {
  return static_cast<std::size_t>(type);
}

bool FaultEngine::apply_command(const FaultSpec& spec, double sim_time_sec) {
  const auto raw_type = static_cast<uint8_t>(spec.type);
  if (!is_valid_type(raw_type)) {
    return false;
  }

  const std::size_t idx = to_index(spec.type);
  auto& ch = channels_[idx];

  if (!spec.enable) {
    ch = FaultChannelState{};
    if (spec.type == FaultType::kImuGyroDrift) {
      gyro_bias_ = Vec3{};
    } else if (spec.type == FaultType::kFootSlip) {
      slip_offset_ = Vec3{};
    }
    return true;
  }

  ch.active = true;
  ch.magnitude = std::max(0.0, spec.magnitude);
  ch.start_time_sec = sim_time_sec;
  ch.end_time_sec = (spec.duration_sec > 0.0) ? (sim_time_sec + spec.duration_sec) : 0.0;
  ch.seed = spec.seed;
  rngs_[idx].seed(spec.seed);

  if (spec.type == FaultType::kImuGyroDrift) {
    gyro_bias_ = Vec3{};
  } else if (spec.type == FaultType::kFootSlip) {
    slip_offset_ = Vec3{};
  }
  return true;
}

void FaultEngine::clear_all() {
  for (auto& ch : channels_) {
    ch = FaultChannelState{};
  }
  gyro_bias_ = Vec3{};
  slip_offset_ = Vec3{};
}

std::array<bool, kNumFaultTypes> FaultEngine::expire_faults(double sim_time_sec) {
  std::array<bool, kNumFaultTypes> expired{};
  for (std::size_t i = 1; i < kNumFaultTypes; ++i) {
    auto& ch = channels_[i];
    if (ch.active && ch.end_time_sec > 0.0 && sim_time_sec >= ch.end_time_sec) {
      ch = FaultChannelState{};
      expired[i] = true;
      if (i == to_index(FaultType::kImuGyroDrift)) {
        gyro_bias_ = Vec3{};
      } else if (i == to_index(FaultType::kFootSlip)) {
        slip_offset_ = Vec3{};
      }
    }
  }
  return expired;
}

bool FaultEngine::is_active(FaultType type) const {
  return channels_[to_index(type)].active;
}

const FaultChannelState& FaultEngine::channel(FaultType type) const {
  return channels_[to_index(type)];
}

ImuSample FaultEngine::process_imu(const ImuSample& raw, double dt_sec) {
  ImuSample out = raw;
  const auto idx = to_index(FaultType::kImuGyroDrift);
  const auto& ch = channels_[idx];

  if (ch.active && dt_sec > 0.0) {
    const double max_bias = baseline_cfg_.max_gyro_bias_radps;
    // Deterministic yaw-dominant bias ramp + mild roll/pitch coupling
    gyro_bias_.z = std::clamp(gyro_bias_.z + ch.magnitude * dt_sec, -max_bias, max_bias);
    gyro_bias_.x = std::clamp(gyro_bias_.x + 0.15 * ch.magnitude * dt_sec, -max_bias, max_bias);
    gyro_bias_.y = std::clamp(gyro_bias_.y - 0.10 * ch.magnitude * dt_sec, -max_bias, max_bias);
  }

  out.gyro.x += gyro_bias_.x;
  out.gyro.y += gyro_bias_.y;
  out.gyro.z += gyro_bias_.z;
  return out;
}

OdomSample FaultEngine::process_leg_odom(const OdomSample& truth, double dt_sec) {
  OdomSample out = truth;

  std::normal_distribution<double> vel_noise(0.0, baseline_cfg_.linear_vel_stddev_mps);
  std::normal_distribution<double> yaw_noise(0.0, baseline_cfg_.yaw_rate_stddev_rps);

  out.linear_vel.x += vel_noise(baseline_rng_);
  out.linear_vel.y += vel_noise(baseline_rng_);
  out.yaw_rate += yaw_noise(baseline_rng_);

  const auto idx = to_index(FaultType::kFootSlip);
  const auto& ch = channels_[idx];

  if (ch.active && dt_sec > 0.0) {
    std::normal_distribution<double> slip_dist(0.0, 1.0);
    // Inject both a directional slip bias and stochastic foot-slip bursts.
    const double slip_vx = ch.magnitude * (0.65 + 0.35 * slip_dist(rngs_[idx]));
    const double slip_vy = ch.magnitude * (0.30 * slip_dist(rngs_[idx]));

    out.linear_vel.x += slip_vx;
    out.linear_vel.y += slip_vy;

    // Integrate slip into the leg-odometry pose estimate (world frame via yaw).
    const double cos_y = std::cos(truth.yaw);
    const double sin_y = std::sin(truth.yaw);
    slip_offset_.x += (slip_vx * cos_y - slip_vy * sin_y) * dt_sec;
    slip_offset_.y += (slip_vx * sin_y + slip_vy * cos_y) * dt_sec;
  }

  out.position.x += slip_offset_.x;
  out.position.y += slip_offset_.y;
  return out;
}

bool FaultEngine::sample_dropout(double magnitude, std::mt19937_64& rng) {
  if (magnitude <= 0.0) {
    return false;
  }
  if (magnitude >= 1.0) {
    return true;
  }
  std::uniform_real_distribution<double> uni(0.0, 1.0);
  return uni(rng) < magnitude;
}

bool FaultEngine::should_drop_lidar() {
  const auto idx = to_index(FaultType::kLidarDropout);
  if (!channels_[idx].active) {
    return false;
  }
  return sample_dropout(channels_[idx].magnitude, rngs_[idx]);
}

bool FaultEngine::should_drop_depth() {
  const auto idx = to_index(FaultType::kDepthDropout);
  if (!channels_[idx].active) {
    return false;
  }
  return sample_dropout(channels_[idx].magnitude, rngs_[idx]);
}

}  // namespace strider::fault_injector
