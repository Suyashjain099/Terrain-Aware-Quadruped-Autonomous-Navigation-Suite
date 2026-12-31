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

#include <algorithm>
#include <cmath>

namespace strider::elevation_map {

ElevationMap::ElevationMap(const ElevationMapConfig& config) : config_(config) {
  nx_ = std::max<std::size_t>(
      1, static_cast<std::size_t>(std::round(config_.size_x_m / config_.resolution_m)));
  ny_ = std::max<std::size_t>(
      1, static_cast<std::size_t>(std::round(config_.size_y_m / config_.resolution_m)));
  cells_.resize(nx_ * ny_);
}

int64_t ElevationMap::world_to_index(double coord) const {
  return static_cast<int64_t>(std::floor(coord / config_.resolution_m));
}

std::size_t ElevationMap::wrap_index(int64_t world_idx, std::size_t size) const {
  const auto n = static_cast<int64_t>(size);
  int64_t mod = world_idx % n;
  if (mod < 0) {
    mod += n;
  }
  return static_cast<std::size_t>(mod);
}

std::size_t ElevationMap::flat_index(int64_t world_ix, int64_t world_iy) const {
  return wrap_index(world_iy, ny_) * nx_ + wrap_index(world_ix, nx_);
}

void ElevationMap::clear_column(int64_t world_ix) {
  const int64_t min_iy = center_iy_ - static_cast<int64_t>(ny_ / 2);
  for (std::size_t iy = 0; iy < ny_; ++iy) {
    cells_[flat_index(world_ix, min_iy + static_cast<int64_t>(iy))] = ElevationCell{};
  }
}

void ElevationMap::clear_row(int64_t world_iy) {
  const int64_t min_ix = center_ix_ - static_cast<int64_t>(nx_ / 2);
  for (std::size_t ix = 0; ix < nx_; ++ix) {
    cells_[flat_index(min_ix + static_cast<int64_t>(ix), world_iy)] = ElevationCell{};
  }
}

void ElevationMap::reset(double center_x, double center_y) {
  std::fill(cells_.begin(), cells_.end(), ElevationCell{});
  center_ix_ = world_to_index(center_x);
  center_iy_ = world_to_index(center_y);
  initialized_ = true;
}

void ElevationMap::move_center(double center_x, double center_y) {
  const int64_t new_ix = world_to_index(center_x);
  const int64_t new_iy = world_to_index(center_y);

  if (!initialized_) {
    reset(center_x, center_y);
    return;
  }

  const int64_t dx = new_ix - center_ix_;
  const int64_t dy = new_iy - center_iy_;
  if (dx == 0 && dy == 0) {
    return;
  }

  if (std::abs(dx) >= static_cast<int64_t>(nx_) || std::abs(dy) >= static_cast<int64_t>(ny_)) {
    reset(center_x, center_y);
    return;
  }

  // Clear only the newly exposed columns along X
  if (dx > 0) {
    const int64_t old_max_x =
        center_ix_ + static_cast<int64_t>(nx_) - static_cast<int64_t>(nx_ / 2) - 1;
    for (int64_t step = 1; step <= dx; ++step) {
      clear_column(old_max_x + step);
    }
  } else if (dx < 0) {
    const int64_t old_min_x = center_ix_ - static_cast<int64_t>(nx_ / 2);
    for (int64_t step = 1; step <= -dx; ++step) {
      clear_column(old_min_x - step);
    }
  }
  center_ix_ = new_ix;

  // Clear only the newly exposed rows along Y
  if (dy > 0) {
    const int64_t old_max_y =
        center_iy_ + static_cast<int64_t>(ny_) - static_cast<int64_t>(ny_ / 2) - 1;
    for (int64_t step = 1; step <= dy; ++step) {
      clear_row(old_max_y + step);
    }
  } else if (dy < 0) {
    const int64_t old_min_y = center_iy_ - static_cast<int64_t>(ny_ / 2);
    for (int64_t step = 1; step <= -dy; ++step) {
      clear_row(old_min_y - step);
    }
  }
  center_iy_ = new_iy;
}

bool ElevationMap::integrate_point(double x, double y, double z, double robot_z,
                                   double pose_z_var_m2) {
  if (!initialized_) {
    reset(x, y);
  }

  const double rel_z = z - robot_z;
  if (rel_z < config_.min_rel_height_m || rel_z > config_.max_rel_height_m) {
    return false;
  }

  const int64_t wix = world_to_index(x);
  const int64_t wiy = world_to_index(y);
  const int64_t min_ix = center_ix_ - static_cast<int64_t>(nx_ / 2);
  const int64_t min_iy = center_iy_ - static_cast<int64_t>(ny_ / 2);

  if (wix < min_ix || wix >= min_ix + static_cast<int64_t>(nx_) || wiy < min_iy ||
      wiy >= min_iy + static_cast<int64_t>(ny_)) {
    return false;
  }

  ElevationCell& cell = cells_[flat_index(wix, wiy)];
  const double meas_var = std::max(config_.min_var_m2, config_.measurement_var_m2 + pose_z_var_m2);

  if (!cell.valid) {
    cell.mean = static_cast<float>(z);
    cell.variance =
        static_cast<float>(std::clamp(meas_var, config_.min_var_m2, config_.max_var_m2));
    cell.max_height = static_cast<float>(z);
    cell.valid = true;
    cell.sample_count = 1;
    return true;
  }

  cell.max_height = std::max(cell.max_height, static_cast<float>(z));

  // If hit sits far above the ground estimate, keep ground mean intact (vertical obstacle/overhang)
  if ((z - static_cast<double>(cell.mean)) > config_.obstacle_height_margin_m) {
    ++cell.sample_count;
    return true;
  }

  // Ground-clearing update: solid obstacles cannot float below the floor, so when a lower
  // return appears after a dynamic obstacle moves away, pull the ground mean down smoothly
  // using the variance-weighted gain — preventing high-variance far-range tilt bounce from
  // carving a phantom canyon across flat concrete or a ramp entrance.
  if ((static_cast<double>(cell.mean) - z) > 0.08) {
    if (pose_z_var_m2 < 0.015) {
      const double p = static_cast<double>(cell.variance);
      const double alpha = std::clamp(p / (p + meas_var), 0.02, 0.20);
      cell.mean = static_cast<float>((1.0 - alpha) * static_cast<double>(cell.mean) + alpha * z);
      cell.variance = static_cast<float>(
          std::clamp(std::max(p, meas_var), config_.min_var_m2, config_.max_var_m2));
      cell.max_height = std::min(cell.max_height,
                                 static_cast<float>(std::max(z, static_cast<double>(cell.mean))));
    } else {
      // Far-range uncertain return: pull only gently via standard Kalman gain
      const double p = static_cast<double>(cell.variance);
      const double k = std::min(0.05, p / (p + meas_var));
      cell.mean = static_cast<float>(static_cast<double>(cell.mean) +
                                     k * (z - static_cast<double>(cell.mean)));
    }
    ++cell.sample_count;
    return true;
  }

  // Recursive 1D Kalman height fusion
  const double p = static_cast<double>(cell.variance);
  const double k = p / (p + meas_var);
  const double new_mean = static_cast<double>(cell.mean) + k * (z - static_cast<double>(cell.mean));
  const double new_var = std::clamp((1.0 - k) * p, config_.min_var_m2, config_.max_var_m2);

  cell.mean = static_cast<float>(new_mean);
  cell.variance = static_cast<float>(new_var);
  ++cell.sample_count;
  return true;
}

void ElevationMap::age(double dt_sec) {
  if (dt_sec <= 0.0) {
    return;
  }
  const float delta_var = static_cast<float>(config_.process_noise_var_per_sec * dt_sec);
  const float max_var = static_cast<float>(config_.max_var_m2);
  const float max_height_decay = static_cast<float>(config_.obstacle_decay_mps * dt_sec);
  for (auto& cell : cells_) {
    if (cell.valid) {
      cell.variance = std::min(cell.variance + delta_var, max_var);
      // Decay max_height gently toward ground mean so moving workers do not leave ghost walls
      if (cell.max_height > cell.mean) {
        cell.max_height = std::max(cell.mean, cell.max_height - max_height_decay);
      }
    }
  }
}

double ElevationMap::origin_x() const {
  return static_cast<double>(center_ix_ - static_cast<int64_t>(nx_ / 2)) * config_.resolution_m;
}

double ElevationMap::origin_y() const {
  return static_cast<double>(center_iy_ - static_cast<int64_t>(ny_ / 2)) * config_.resolution_m;
}

const ElevationCell& ElevationMap::at_grid(std::size_t ix, std::size_t iy) const {
  const int64_t wix = center_ix_ - static_cast<int64_t>(nx_ / 2) + static_cast<int64_t>(ix);
  const int64_t wiy = center_iy_ - static_cast<int64_t>(ny_ / 2) + static_cast<int64_t>(iy);
  return cells_[flat_index(wix, wiy)];
}

ElevationCell& ElevationMap::at_grid_mut(std::size_t ix, std::size_t iy) {
  const int64_t wix = center_ix_ - static_cast<int64_t>(nx_ / 2) + static_cast<int64_t>(ix);
  const int64_t wiy = center_iy_ - static_cast<int64_t>(ny_ / 2) + static_cast<int64_t>(iy);
  return cells_[flat_index(wix, wiy)];
}

void ElevationMap::grid_to_world(std::size_t ix, std::size_t iy, double& wx, double& wy) const {
  wx = origin_x() + (static_cast<double>(ix) + 0.5) * config_.resolution_m;
  wy = origin_y() + (static_cast<double>(iy) + 0.5) * config_.resolution_m;
}

const ElevationCell* ElevationMap::at_world(double wx, double wy) const {
  const int64_t wix = world_to_index(wx);
  const int64_t wiy = world_to_index(wy);
  const int64_t min_ix = center_ix_ - static_cast<int64_t>(nx_ / 2);
  const int64_t min_iy = center_iy_ - static_cast<int64_t>(ny_ / 2);

  if (wix < min_ix || wix >= min_ix + static_cast<int64_t>(nx_) || wiy < min_iy ||
      wiy >= min_iy + static_cast<int64_t>(ny_)) {
    return nullptr;
  }
  return &cells_[flat_index(wix, wiy)];
}

}  // namespace strider::elevation_map
