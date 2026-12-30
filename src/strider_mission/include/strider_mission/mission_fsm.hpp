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

#ifndef STRIDER_MISSION__MISSION_FSM_HPP_
#define STRIDER_MISSION__MISSION_FSM_HPP_

#include <cstdint>
#include <string>

namespace strider::mission {

/// Mission FSM states matching strider_msgs/msg/MissionStatus constants.
enum class MissionState : uint8_t {
  kIdle = 0,
  kNavigating = 1,
  kWaitingObstacle = 2,
  kReplanning = 3,
  kDegradedUncertainty = 4,
  kSafeStop = 5,
};

struct MissionFsmConfig {
  double goal_tolerance_m{0.35};
  double wait_timeout_sec{3.0};
  double degraded_timeout_sec{5.0};
  uint32_t max_replans{5};
  uint32_t slip_rejection_threshold{3};
  bool fail_on_position_std_degraded{false};  ///< Optional strict mode for anchored localization

  bool enable_backup_recovery{true};   ///< Reverse briefly during REPLANNING to clear blind spots
  double backup_duration_sec{2.5};     ///< Duration per backup maneuver (~0.62 m at 0.25 m/s)
  uint32_t max_backups{2};             ///< Max backup attempts per blocked episode
  uint32_t backup_trigger_replans{2};  ///< First replan count triggering backup (then +4)
};

struct MissionInputs {
  double now_sec{0.0};
  bool has_goal{false};
  bool new_goal{false};
  double distance_to_goal_m{0.0};
  bool path_blocked{false};
  bool slip_detected{false};
  uint32_t consecutive_rejections{0};
  bool estimator_degraded{false};
};

struct MissionOutputs {
  MissionState state{MissionState::kIdle};
  bool allow_motion{false};
  bool goal_completed{false};
  uint32_t replan_count{0};
  std::string detail;
  bool request_backup{false};
};

/**
 * @brief Deterministic, ROS-free safety Finite State Machine for autonomous missions.
 */
class MissionFsm {
 public:
  explicit MissionFsm(const MissionFsmConfig& config = {});

  void reset();
  MissionState state() const {
    return state_;
  }
  uint32_t replan_count() const {
    return replan_count_;
  }

  MissionOutputs step(const MissionInputs& in);

 private:
  void transition_to(MissionState next, double now_sec);

  MissionFsmConfig config_{};
  MissionState state_{MissionState::kIdle};
  double state_enter_sec_{0.0};
  uint32_t replan_count_{0};
  bool backup_active_{false};
  double backup_start_sec_{0.0};
  uint32_t backups_used_{0};
};

}  // namespace strider::mission

#endif  // STRIDER_MISSION__MISSION_FSM_HPP_
